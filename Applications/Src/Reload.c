#include "Reload.h"
#include "Servo.h"
#include "Draw.h"

/* 换弹测试参数 (后续接真实换弹状态机时替换) */
#define RELOAD_SERVO1_IDLE_ANGLE  128    
#define RELOAD_SERVO2_IDLE_ANGLE  123
#define RELOAD_SERVO3_IDLE_ANGLE  123   
#define SERVO_RELOAD_ANGLE        30   /* 换弹舵机角度 */
#define RELOAD_G6220_WAIT_MS     2300  
#define RELOAD_SERVO_WAIT_MS     1800  
#define RELOAD_ELE_DOWN_MS       1500   
#define RELOAD_SERVO_MOVE_MS     1000  
#define RELOAD_STEP_DEG   1.05f    /* MIT 位置目标 (弧度) */
#define RELOAD_KP         1.0f     /* MIT 位置增益 (范围 0~500) */
#define RELOAD_KD         0.2f     /* MIT 速度阻尼 (范围 0~5) */
#define RELOAD_TO_ZERO_KP 0.5f
#define RELOAD_TO_ZERO_KD 0.1f
#define RELOAD_FULL_TURN_RAD  6.283185307f  /* 环绕: 一圈 360° = 2π rad */

/* 回零斜坡: 整圈走完后缓慢反转 300° 回到零点。
 * 用斜坡逼近而不是一次跳变目标 —— 一次性跳 5.25 rad 的力矩是前进一步的 5 倍
 * (τ = Kp·Δp), 会直接甩飞; 斜坡速度与 Kp 解耦, 想多慢就多慢。 */
#define RELOAD_TO_ZERO_SPEED   2.0f                            /* rad/s, 5.25 rad 约 4 秒转完 */
#define RELOAD_TO_ZERO_STEP    (RELOAD_TO_ZERO_SPEED / 500.0f) /* 每周期步长 (控制周期 2ms = 500Hz) */

#define RELOAD_REACH_ERR 0.05f/* 到位判断误差 (弧度) */

/* 前三次换弹每次正转 120° (2 步 × 60°), 三次共 360°;
 * 第四次不换槽, 反转 360° 回零, 到位后再拉一次弓。 */
#define RELOAD_ADVANCE_TIMES  3

uint16_t Servo_order = 1;
uint16_t Ele_order = 1;
uint8_t  Reload_Done = 0;
static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;
static float         reload_target_pos = 0.0f;  /* 累计目标位置 (rad), 相对上电零点 */
static uint8_t       reload_times     = 0;      /* 已完成的换弹次数 (0..RELOAD_ADVANCE_TIMES) */
static uint8_t       reload_zeroDrawn = 0;      /* 反转回零后是否已请求拉弓 */
/**
 * @brief 换弹机构初始化: 使能 6220 电机, 舵机回待机角
 */
void Gimbal_Init(void)
{
    G6220_Enable();          /* 使能成功后电机指示灯由红变绿 */
  
    reload_target_pos = 0.0f;
    G6220_Set_Rate();
    ServoSetAngle(&htim1, TIM_CHANNEL_1, RELOAD_SERVO1_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_2, RELOAD_SERVO2_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_3, RELOAD_SERVO3_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);

}

/**
 * @brief 写入 MIT 控制输出 (位置用弧度, 与 G6220_setParameter 口径一致)
 */
void G6220_Set_Rate(void)
{
    G6220s_Row.outPosition = reload_target_pos;   /* 初始为 0, 由 Reload_Rotate_Step 累加 */
    G6220s_Row.outSpeed    = 0.0f;
    G6220s_Row.outKp       = RELOAD_KP;
    G6220s_Row.outKd       = RELOAD_KD;
    G6220s_Row.outTorque   = 0.0f;
}

/* 换弹序号 -> TIM1 通道映射 */
uint32_t ReloadServoChannel(uint16_t order)
{
    switch (order)
    {
    case 1:  return TIM_CHANNEL_1;
    case 2:  return TIM_CHANNEL_2;
    case 3:  return TIM_CHANNEL_3;
    default: return TIM_CHANNEL_1;
    }
}
uint32_t ReloadServoAngle(uint16_t order){
    switch (order)
    {
    case 1:  return RELOAD_SERVO1_IDLE_ANGLE;
    case 2:  return RELOAD_SERVO2_IDLE_ANGLE;
    case 3:  return RELOAD_SERVO3_IDLE_ANGLE;
    default: return RELOAD_SERVO1_IDLE_ANGLE;
    }
}
uint32_t ReloadEleGPIO(uint16_t order){
    switch (order)
    {
    case 1:  return GPIO_PIN_12;
    case 2:  return GPIO_PIN_13;
    case 3:  return GPIO_PIN_14;
    default: return GPIO_PIN_12;
    }
};
/**
 * @brief 换弹旋转一步: 目标位置在当前零点基础上累加 60°, 满一圈(360°)环绕
 * @note  替换原来的"重设零点 + 固定目标"方式
 */
void Reload_Rotate_Step(void)
{
    reload_target_pos += RELOAD_STEP_DEG;             /* 目标 +60° */

    G6220s_Row.outPosition = reload_target_pos;
}
uint8_t Reload_Reached(void)
{
    float err = reload_target_pos - G6220s_Row.realAngle;
    if (err < 0) err = -err;
    return (uint8_t)(err <= RELOAD_REACH_ERR);
}
void G6220_To_Zero(void)
{
    reload_target_pos = 0.0f;   /* 归零 */
    G6220s_Row.outPosition = reload_target_pos;
}
/**
 * @brief 换弹流程 (非阻塞, 需周期调用)
 *
 * @note  调试阶段屏蔽了拉弓(Draw): Shoot() 进入换弹阶段即开始换弹,
 *        当前舵机推出 -> 停留 RELOAD_SERVO_WAIT_MS -> 回位 -> 推进换弹序号。
 *        完成后置 Reload_Done=1, 由 Shoot() 单独判定就绪。
 */
void Reload(void)
{
    switch (reload_phase)
    {
    case RELOAD_IDLE:
        /* 调试换弹: 不再等拉弓到位(draw_phase==DRAW_RESET), Shoot() 进入换弹阶段即开始 */
        //if (draw_phase == DRAW_RESET && !Reload_Done)   /* 拉弓到位, 开始换弹 */
        if (!Reload_Done)
        {
            if (reload_times < RELOAD_ADVANCE_TIMES)
            {
                /* 前三次: 正转第一步 (+60°), 本次换弹共两步 = 120° */
                G6220s_Row.outKp = RELOAD_KP;
                G6220s_Row.outKd = RELOAD_KD;
                Reload_Rotate_Step();
                reload_phase = RELOAD_MOVE;
            }
            else
            {
                /* 第四次: 不换槽, 直接反转 360° 回零 */
                G6220s_Row.outKp = RELOAD_TO_ZERO_KP;
                G6220s_Row.outKd = RELOAD_TO_ZERO_KD;
                reload_zeroDrawn = 0;
                reload_phase     = RELOAD_TO_ZERO;
            }
        }
        break;

    case RELOAD_MOVE:
        if (Reload_Reached())
        {
            reload_tick  = HAL_GetTick();
            reload_phase = RELOAD_SERVO_MOVE;   /* 舵机推出 */
        }
        break;

    case RELOAD_SERVO_MOVE:

        if ((HAL_GetTick() - reload_tick) >= RELOAD_SERVO_MOVE_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order),
                      ReloadServoAngle(Servo_order) - SERVO_RELOAD_ANGLE);
            reload_phase = RELOAD_ELE;
        }
        break;
    case RELOAD_ELE:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_ELE_DOWN_MS)
        {
            HAL_GPIO_TogglePin(GPIOB, ReloadEleGPIO(Ele_order));
            reload_phase = RELOAD_SERVO_BACK;
        }
        break;
    case RELOAD_SERVO_BACK:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_SERVO_WAIT_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), ReloadServoAngle(Servo_order));
            reload_phase = RELOAD_WAIT;
        }
        break;

    case RELOAD_WAIT:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_G6220_WAIT_MS)
        {
            reload_times++;                    /* 本次换弹动作完成 */
            Servo_order++;
            Ele_order++;
            if (Ele_order > 3)
            {
                Ele_order = 1;
            }
            if (Servo_order > 3)
            {
                Servo_order = 1;
            }

            /* 前三次: 再正转一步 (+60°), 本次换弹合计 120° */
            G6220s_Row.outKp = RELOAD_KP;
            G6220s_Row.outKd = RELOAD_KD;
            Reload_Rotate_Step();
            Reload_Done  = 1;
            reload_phase = RELOAD_IDLE;
        }
        break;

    case RELOAD_TO_ZERO:
        if (!reload_zeroDrawn)
        {
            /* 斜坡逼近零点: 目标每周期只降一点, 速度由 RELOAD_TO_ZERO_SPEED 决定 */
            reload_target_pos -= RELOAD_TO_ZERO_STEP;
            if (reload_target_pos > 0.0f)
            {
                G6220s_Row.outPosition = reload_target_pos;
                break;
            }

            G6220_To_Zero();          /* 精确落到 0 */
            G6220_Set_Rate();         /* 恢复换弹那套增益 */
            //Draw_RequestOnce();     /* 调试换弹: 反转到位不再拉弓 */
            reload_zeroDrawn = 1;
        }
        /* 调试换弹: 原等 Draw_Done(拉弓完成), 改为等电机真正回到零点 */
        else if (Reload_Reached())
        //else if (Draw_Done)
        {
            reload_times = 0;         /* 一个完整周期结束, 下次重新从"前三次"开始 */
            Reload_Done  = 1;
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_12);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_13);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
            reload_phase = RELOAD_IDLE;
        }
        break;
    }
}
