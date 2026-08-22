#include "Draw.h"
#include "Shoot.h"
#include "M3508_Motor.h"
#include "pid.h"

/* 固定旋转角度 (编码器计数, 8192 = 1 圈, 16384 = 2 圈) */
#define DRAW_ANGLE 600000

/* 方向约定: +1 = totalAngle 增大方向。
 * 左电机 drawback=顺时针, reset=逆时针; 右电机与之镜像。
 * 若实际接线导致顺/逆时针反了, 翻转下列符号即可。 */
#define DRAW_LEFT_BACK_DIR   (-1)
#define DRAW_LEFT_RESET_DIR  1
#define DRAW_RIGHT_BACK_DIR  1
#define DRAW_RIGHT_RESET_DIR (-1)

/* 到位死区 (编码器计数) */
#define DRAW_REACH_ERR   300

/* ================================================================
 * 双环串级 PID 参数 (与 M6020/Aiming 同结构)
 * 外环(位置环): totalAngle 误差 -> 目标速度 (RPM)
 * 内环(速度环): 速度误差 -> 电流
 * 以下数值需按实际负载整定。
 * ================================================================ */

/* --- 外环: 位置环 (编码器计数 -> 目标速度 RPM) --- */
#define DRAW_POS_KP          0.6f
#define DRAW_POS_KI          0.0f
#define DRAW_POS_KD          1.0f
#define DRAW_POS_KF          0.0f
#define DRAW_POS_MAXOUT      1500.0f                /* 外环输出硬限幅 = 目标速度上限 (RPM) */
#define DRAW_POS_INTLIMIT    400.0f                /* 外环积分限幅 (RPM) */
#define DRAW_SPD_LIMIT       1500.0f                /* 期望最大转速限幅 (RPM) */

/* --- 内环: 速度环 (RPM -> 电流) --- */
#define DRAW_SPD_KP          10.0f
#define DRAW_SPD_KI          0.02f
#define DRAW_SPD_KD          0.1f
#define DRAW_SPD_KF          0.2f
#define DRAW_SPD_MAXOUT      ((float)M3508_MaxOutput)   /* 内环输出限幅 = 电流上限 */
#define DRAW_SPD_INTLIMIT    5000.0f

/* 每个电机一套 位置环 + 速度环 */
static pid_advanced_t Draw_PosPID[TotalNum];
static pid_advanced_t Draw_SpdPID[TotalNum];

DrawPhase_t draw_phase = DRAW_IDLE;
uint8_t      Draw_Done  = 0;


/**
 * @brief 初始化双环串级 PID 参数
 */
void Draw_Init(void)
{
    for (int i = 0; i < TotalNum; i++)
    {
        PID_Advanced_Init(&Draw_PosPID[i],
                          DRAW_POS_KP, DRAW_POS_KD, DRAW_POS_KI, DRAW_POS_KF,
                          DRAW_POS_MAXOUT, DRAW_POS_INTLIMIT);

        PID_Advanced_Init(&Draw_SpdPID[i],
                          DRAW_SPD_KP, DRAW_SPD_KD, DRAW_SPD_KI, DRAW_SPD_KF,
                          DRAW_SPD_MAXOUT, DRAW_SPD_INTLIMIT);
    }

    /* 初始目标角清零 (待机时由 Draw 锁定当前位置) */
    M3508_Array[Draw_Left].targetAngle  = 0;
    M3508_Array[Draw_Right].targetAngle = 0;
}

/**
 * @brief 单电机双环串级控制: 位置环 -> 速度环 -> 电流
 * @note  目标角直接取自 motor->targetAngle
 */
int16_t Draw_CascadeCtrl(M3508s_t *motor, uint8_t index)
{
    /* 外环: 位置误差 -> 目标速度 */
    float targetSpeed = PID_Advanced_Calc(&Draw_PosPID[index],
                                          (float)motor->targetAngle,
                                          (float)motor->totalAngle);

    /* 显式速度限幅 (防止位置增益过大导致疯转) */
    if (targetSpeed >  DRAW_SPD_LIMIT) targetSpeed =  DRAW_SPD_LIMIT;
    if (targetSpeed < -DRAW_SPD_LIMIT) targetSpeed = -DRAW_SPD_LIMIT;

    motor->targetSpeed = (int16_t)targetSpeed;   /* 记录目标速度 (调试观察) */

    /* 内环: 速度误差 -> 电流 */
    float outCurrent = PID_Advanced_Calc(&Draw_SpdPID[index],
                                         targetSpeed,
                                         (float)motor->realSpeed);

    return (int16_t)outCurrent;
    
}

/**
 * @brief 到位判断: |targetAngle - totalAngle| <= 死区
 */
static uint8_t Draw_Reached(M3508s_t *motor)
{
    int32_t err = motor->targetAngle - motor->totalAngle;
    if (err < 0) err = -err;
    return (uint8_t)(err <= DRAW_REACH_ERR);
}

/**
 * @brief 拉弓控制 (非阻塞, 需周期调用)
 *
 * @note  Shoot_State==0 时开始拉弓: 左电机顺时针 + 右电机逆时针转 DRAW_ANGLE,
 *        到位后进入复位 (左逆时针 + 右顺时针回起点), 复位完成后置 Draw_Done。
 *        每周期更新两电机输出电流, 由 Robot_Control 统一发送到 CAN2 (0x200)。
 */
void Draw(void)
{
    switch (draw_phase)
    {
    case DRAW_IDLE:
        if (Shoot_State == 0 && !Draw_Done)   /* 收到拉弓请求 */
        {
            /* 清 PID 积分/微分残留, 避免新周期起步冲击 */
            for (int i = 0; i < TotalNum; i++)
            {
                PID_Advanced_Clear(&Draw_PosPID[i]);
                PID_Advanced_Clear(&Draw_SpdPID[i]);
            }
            draw_phase = DRAW_BACK;
        }
        M3508_Array[Draw_Left].targetAngle  = 0;
        M3508_Array[Draw_Right].targetAngle = 0;
        break;

    case DRAW_BACK:
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_ANGLE;
        M3508_Array[Draw_Right].targetAngle = DRAW_RIGHT_BACK_DIR * DRAW_ANGLE;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            draw_phase = DRAW_RESET;   /* 拉弓到位, 开始复位 (与换弹并行) */
        }
        break;

    case DRAW_RESET:
        M3508_Array[Draw_Left].targetAngle  = 0; 
        M3508_Array[Draw_Right].targetAngle = 0;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            Draw_Done  = 1;            /* 复位完成 */
            draw_phase = DRAW_IDLE;
        }
        break;
    }


}
