#include "Draw.h"
#include "Shoot.h"
#include "M3508_Motor.h"
#include "pid.h"

/* 固定旋转角度 + 方向约定见 Draw.h (DRAW_ANGLE / DRAW_IDLE_ANGLE / *_BACK_DIR) */

/* 复位方向 (仅标零推进用) */
#define DRAW_LEFT_RESET_DIR  1
#define DRAW_RIGHT_RESET_DIR (-1)

/* 到位死区 (编码器计数) */
#define DRAW_REACH_ERR   300

/* 拉弓到位后的满弓保持时间 (ms):
 * 3508 顶到满弓位后停住, 同时让发射舵机归位, 等舵机回位 + 稳定后再返回。
 * 500ms ≈ 舵机行程(~0.3s) + 到位后 0.2s (舵机没有位置反馈, 用时间近似)。 */
#define DRAW_BACK_HOLD_MS   500

/* ================================================================

 * 外环(位置环): totalAngle 误差 -> 目标速度 (RPM)
 * 内环(速度环): 速度误差 -> 电流

 * ================================================================ */

/* --- 外环: 位置环 (编码器计数 -> 目标速度 RPM) --- */
#define DRAW_POS_KP          0.6f
#define DRAW_POS_KI          0.0f
#define DRAW_POS_KD          1.0f
#define DRAW_POS_KF          0.0f
#define DRAW_POS_MAXOUT      5000.0f                /* 外环输出硬限幅 = 目标速度上限 (RPM) */
#define DRAW_POS_INTLIMIT    400.0f                /* 外环积分限幅 (RPM) */
#define DRAW_SPD_LIMIT       5000.0f                /* 期望最大转速限幅 (RPM) */

/* --- 内环: 速度环 (RPM -> 电流) --- */
#define DRAW_SPD_KP          10.0f
#define DRAW_SPD_KI          0.02f
#define DRAW_SPD_KD          0.1f
#define DRAW_SPD_KF          0.2f
#define DRAW_SPD_MAXOUT      ((float)M3508_MaxOutput)   /* 内环输出限幅 = 电流上限 */
#define DRAW_SPD_INTLIMIT    7000.0f

/* ================================================================
 * 上电标零 (Draw_SetZero) 参数
 * 上电后两电机同向慢速推进撞平行板, 分别检测电流幅值突变判断撞板,
 * 撞到瞬间该侧停机并记录该位置为新零点基准 (motor->zeroAngle)。
 * ================================================================ */


#define DRAW_ZERO_SPD         500.0f     /* 推进转速 (RPM), 慢速靠近避免硬冲击 */
#define DRAW_ZERO_CUR_TH      2000       /* 撞板判定电流阈值 (|realCurrent| 计数, 819.2=1A) */
#define DRAW_ZERO_CUR_LIMIT   8000.0f    /* 标零期间输出电流限幅 (低于正常 DRAW_SPD_MAXOUT) */
#define DRAW_ZERO_HIT_CNT     5          /* 连续 N 帧超阈值才判定撞板 (去抖, 2ms/帧) */
#define DRAW_ZERO_SPD_STOP    100        /* 撞板判定转速阈值 (|realSpeed| RPM, 取给定 500 的 1/5) */
#define DRAW_ZERO_TIMEOUT_MS  5000       /* 单侧超时保护 (ms): 超时按当前位置记零并停机 */

/* 标零专用速度环 (独立于拉弓用的 Draw_SpdPID, 便于单独整定推进/堵转电流) */
#define DRAW_ZERO_SPD_KP      2.0f
#define DRAW_ZERO_SPD_KI      0.02f
#define DRAW_ZERO_SPD_KD      0.1f
#define DRAW_ZERO_SPD_KF      0.0f

/* 每个电机一套 位置环 + 速度环 */
static pid_advanced_t Draw_PosPID[TotalNum];
static pid_advanced_t Draw_SpdPID[TotalNum];

/* 标零专用速度环 + 状态 */
static pid_advanced_t Draw_ZeroPID[TotalNum];
static uint8_t        Draw_ZeroHomed[TotalNum];   /* 每侧是否已撞板标定 */
static uint8_t        Draw_ZeroHitCnt[TotalNum];  /* 每侧连续超阈值帧计数 */
static uint32_t       Draw_ZeroTick = 0;          /* 标零起始时刻 (首次调用时记录) */
static uint32_t       Draw_HoldTick = 0;          /* 满弓保持起始时刻 */

DrawPhase_t draw_phase    = DRAW_IDLE;
uint8_t     Draw_Done     = 0;
uint8_t     Draw_ZeroDone = 0;
uint8_t     Draw_ZeroTimeout = 0;     /* 1 = 标零超时, 已强制停机 (调试观察用) */
static uint8_t Draw_PowerOnReq = 1;   /* 上电标零完成后自动拉弓一次 */

/**
 * @brief 上电标零 (非阻塞, 需周期调用, 完成前不要跑正常拉弓)
 *
 * @note  两电机同向慢速推进撞平行板, 分别检测各侧电流幅值突变判断撞板:
 *        撞到瞬间该侧停机, 并把撞板位置 totalAngle 记为该侧零点 zeroAngle。
 *        两侧都标定后清 PID 残留、置 Draw_ZeroDone=1。
 *        每周期写入 outCurrent, 由 Robot_Control 统一发送到 CAN2 (0x200)。
 *        超时保护: 超过 DRAW_ZERO_TIMEOUT_MS 仍未撞到, 强制输出 0 停机,
 *        不伪造零点、不置 Draw_ZeroDone (停留在标零状态)。
 */
void Draw_SetZero(void)
{
    if (Draw_ZeroDone) return;

    if (Draw_ZeroTick == 0) Draw_ZeroTick = HAL_GetTick();   /* 首次调用开始计时 */

    for (int i = 0; i < TotalNum; i++)
    {
        M3508s_t *motor = &M3508_Array[i];

        if (Draw_ZeroHomed[i] || Draw_ZeroTimeout)   /* 该侧已撞板 / 整体已超时: 停机保持 */
        {
            motor->outCurrent = 0;
            continue;
        }

        float dir = (i == Draw_Left) ? (float)DRAW_LEFT_RESET_DIR : (float)DRAW_RIGHT_RESET_DIR;

        /* 速度环推进: 撞板后实测速度掉到 0, 环输出电流迅速顶到限幅 */
        float out = PID_Advanced_Calc(&Draw_ZeroPID[i],
                                      DRAW_ZERO_SPD * dir,
                                      (float)motor->realSpeed);
        if (out >  DRAW_ZERO_CUR_LIMIT) out =  DRAW_ZERO_CUR_LIMIT;
        if (out < -DRAW_ZERO_CUR_LIMIT) out = -DRAW_ZERO_CUR_LIMIT;
        motor->outCurrent = (int16_t)out;

        /* 撞板判定: 电流超阈值 且 转速塌下来, 连续 N 帧 (去抖, 防单帧噪声误判)
         * 带载爬升时速度贴着 DRAW_ZERO_SPD, 只有真顶到板速度才会掉到 DRAW_ZERO_SPD_STOP 以下 */
        int32_t cur = motor->realCurrent;
        if (cur < 0) cur = -cur;
        int32_t spd = motor->realSpeed;
        if (spd < 0) spd = -spd;

        if (cur > DRAW_ZERO_CUR_TH && spd < DRAW_ZERO_SPD_STOP)
        {
            if (++Draw_ZeroHitCnt[i] >= DRAW_ZERO_HIT_CNT)
            {
                motor->zeroAngle  = motor->totalAngle;   /* 记录撞板位置为新零点 */
                motor->outCurrent = 0;                   /* 该侧立即停机 */
                Draw_ZeroHomed[i] = 1;
                Draw_ZeroHitCnt[i] = 0;
            }
        }
        else
        {
            Draw_ZeroHitCnt[i] = 0;                      /* 条件不满足, 重新计数 */
        }
    }

    /* 超时保护: 阈值过高/无板/反馈丢失等异常时强制输出 0 停机.
     * 不伪造零点, 也不置 Draw_ZeroDone —— 留在标零状态, 每帧继续压 0,
     * 避免带着错误的零点进入正常拉弓/待机流程 (那会导致满速反转). */
    if (!Draw_ZeroTimeout && (HAL_GetTick() - Draw_ZeroTick) >= DRAW_ZERO_TIMEOUT_MS)
    {
        Draw_ZeroTimeout = 1;
        for (int i = 0; i < TotalNum; i++)
        {
            M3508_Array[i].outCurrent = 0;
        }
    }

    /* 两侧都标定完成: 清 PID 残留, 归零目标角, 交棒给正常拉弓逻辑 */
    if (Draw_ZeroHomed[Draw_Left] && Draw_ZeroHomed[Draw_Right])
    //if (Draw_ZeroHomed[Draw_Right])
    {
        for (int i = 0; i < TotalNum; i++)
        {
            PID_Advanced_Clear(&Draw_ZeroPID[i]);
            PID_Advanced_Clear(&Draw_PosPID[i]);
            PID_Advanced_Clear(&Draw_SpdPID[i]);
        }
        Draw_ZeroDone = 1;
    }
}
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

        PID_Advanced_Init(&Draw_ZeroPID[i],
                          DRAW_ZERO_SPD_KP, DRAW_ZERO_SPD_KD, DRAW_ZERO_SPD_KI, DRAW_ZERO_SPD_KF,
                          DRAW_ZERO_CUR_LIMIT, DRAW_ZERO_CUR_LIMIT);

        Draw_ZeroHomed[i]  = 0;
        Draw_ZeroHitCnt[i] = 0;
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_IDLE_ANGLE;
        M3508_Array[Draw_Right].targetAngle  = DRAW_RIGHT_BACK_DIR  * DRAW_IDLE_ANGLE;
    }

    Draw_ZeroTick = 0;   /* 由 Draw_SetZero 首次调用时重新起算 */
    Draw_ZeroDone = 0;
    Draw_ZeroTimeout = 0;

}

/**
 * @brief 请求再拉一次弓 (供换弹流程在反转回零到位后调用)
 * @note  清 Draw_Done 并置请求标志, Draw() 会在 DRAW_IDLE 启动一轮完整拉弓,
 *        复位完成后重新置 Draw_Done=1 —— 调用方用 Draw_Done 判定是否结束。
 */
void Draw_RequestOnce(void)
{
    Draw_Done       = 0;
    Draw_PowerOnReq = 1;
}

/**
 * @brief 有效位置: 相对标零零点的角度 (totalAngle 为绝对累计角)
 */
static int32_t Draw_GetPos(const M3508s_t *motor)
{
    return motor->totalAngle - motor->zeroAngle;
}

/**
 * @brief 单电机双环串级控制: 位置环 -> 速度环 -> 电流
 * @note  目标角直接取自 motor->targetAngle (相对标零零点)
 */
int16_t Draw_CascadeCtrl(M3508s_t *motor, uint8_t index)
{
    /* 外环: 位置误差 -> 目标速度 */
    float targetSpeed = PID_Advanced_Calc(&Draw_PosPID[index],
                                          (float)motor->targetAngle,
                                          (float)Draw_GetPos(motor));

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
 * @brief 到位判断: |targetAngle - 有效位置| <= 死区
 */
uint8_t Draw_Reached(M3508s_t *motor)
{
    int32_t err = motor->targetAngle - Draw_GetPos(motor);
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
        /* 上电自动拉弓一次; 之后由 Shoot_State == 0 (发射后) 或 Draw_RequestOnce 触发 */
        if ((Shoot_State == 0 || Draw_PowerOnReq) && !Draw_Done)
        {
            Draw_PowerOnReq = 0;   /* 上电自动拉弓只触发一次, 之后靠 Shoot_State */
            /* 清 PID 积分/微分残留, 避免新周期起步冲击 */
            for (int i = 0; i < TotalNum; i++)
            {
                PID_Advanced_Clear(&Draw_PosPID[i]);
                PID_Advanced_Clear(&Draw_SpdPID[i]);
            }
            /* 拉弓开始: 按下发射舵机。发射后那条路径里 Shoot 已经按下了, 这里重复写同一角度;
             * 上电自动拉弓也在这里按下, 等 3508 到位后在 DRAW_BACK 完成时回位。 */
            ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
            draw_phase = DRAW_BACK;
        }

        break;

    case DRAW_BACK:
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_ANGLE;
        M3508_Array[Draw_Right].targetAngle = DRAW_RIGHT_BACK_DIR * DRAW_ANGLE;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            /* 拉弓到位: 3508 先停在满弓位, 发射舵机开始归位 */
            ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);
            Draw_HoldTick = HAL_GetTick();
            draw_phase    = DRAW_HOLD;
        }
        break;

    case DRAW_HOLD:
        /* 满弓保持: 舵机在这段时间里回位, DRAW_BACK_HOLD_MS 之后 3508 才返回 */
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_ANGLE;
        M3508_Array[Draw_Right].targetAngle = DRAW_RIGHT_BACK_DIR * DRAW_ANGLE;
        if ((HAL_GetTick() - Draw_HoldTick) >= DRAW_BACK_HOLD_MS)
        {
            draw_phase = DRAW_RESET;
        }
        break;

    case DRAW_RESET:
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_IDLE_ANGLE;
        M3508_Array[Draw_Right].targetAngle  = DRAW_RIGHT_BACK_DIR  * DRAW_IDLE_ANGLE;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            Draw_Done  = 1;            /* 复位完成 */
            draw_phase = DRAW_IDLE;
        }
        break;
    }


}
