#include "Reload.h"
#include "Servo.h"
#include "Shoot.h"

/* 换弹测试参数 (后续接真实换弹状态机时替换) */
#define RELOAD_SERVO_IDLE_ANGLE  0     /* 待机角度 */
#define SERVO_RELOAD_ANGLE       90    /* 换弹舵机角度 */
#define RELOAD_SERVO_WAIT_MS     1000  /* 换弹舵机停留时间 (非阻塞) */
#define RELOAD_STEP_DEG   1.07f    /* MIT 位置目标 (弧度) */
#define RELOAD_KP         1.5f     /* MIT 位置增益 (范围 0~500) */
#define RELOAD_KD         0.3f     /* MIT 速度阻尼 (范围 0~5) */


uint16_t Servo_order = 1;
static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;
static uint32_t ReloadServoChannel(uint16_t order);
/**
 * @brief 换弹机构初始化: 使能 6220 电机, 舵机回待机角
 */
void Gimbal_Init(void)
{
    G6220_Enable();   /* 使能成功后电机指示灯由红变绿 */
    G6220_Set_Rate();
    ServoSetAngle(&htim1, TIM_CHANNEL_1, RELOAD_SERVO_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_2, RELOAD_SERVO_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_3, RELOAD_SERVO_IDLE_ANGLE);
}

/**
 * @brief 写入 MIT 控制输出 (位置用弧度, 与 G6220_setParameter 口径一致)
 */
void G6220_Set_Rate(void)
{
    G6220s_Row.outPosition = RELOAD_STEP_DEG;
    G6220s_Row.outSpeed    = 0.0f;
    G6220s_Row.outKp       = RELOAD_KP;
    G6220s_Row.outKd       = RELOAD_KD;
    G6220s_Row.outTorque   = 0.0f;
}

/* 换弹序号 -> TIM1 通道映射 */
static uint32_t ReloadServoChannel(uint16_t order)
{
    switch (order)
    {
    case 1:  return TIM_CHANNEL_1;
    case 2:  return TIM_CHANNEL_2;
    case 3:  return TIM_CHANNEL_3;
    default: return TIM_CHANNEL_1;
    }
}


/**
 * @brief 换弹流程 (非阻塞, 需周期调用)
 *
 * @note  Shoot_State==0 时开始换弹: 当前舵机推出 -> 停留
 *        RELOAD_SERVO_WAIT_MS -> 回位 -> 推进换弹序号。
 *        完成后置 Shoot_State=1 表示就绪。
 */
void Reload(void)
{
    switch (reload_phase)
    {
    case RELOAD_IDLE:
        if (Shoot_State == 0)   /* 收到换弹请求 */
        {
            G6220_Save_Pos_Zero();
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), SERVO_RELOAD_ANGLE);
            reload_tick  = HAL_GetTick();
            reload_phase = RELOAD_WAIT;
        }
        break;

    case RELOAD_WAIT:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_SERVO_WAIT_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), RELOAD_SERVO_IDLE_ANGLE);
            Servo_order++;
            if (Servo_order > 3)
            {
                Servo_order = 1;
            }
            G6220_Save_Pos_Zero();
            Shoot_State = 1;   /* 换弹完成, 恢复就绪 */
            reload_phase = RELOAD_IDLE;
        }
        break;
    }
}
