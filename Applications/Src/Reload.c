#include "Reload.h"
#include "Servo.h"
#include "Draw.h"

/* 换弹测试参数 (后续接真实换弹状态机时替换) */
#define RELOAD_SERVO_IDLE_ANGLE  0     /* 待机角度 */
#define SERVO_RELOAD_ANGLE       60    /* 换弹舵机角度 */
#define RELOAD_SERVO_WAIT_MS     3000  /* 换弹舵机停留时间 (非阻塞) */
#define RELOAD_STEP_DEG   1.05f    /* MIT 位置目标 (弧度) */
#define RELOAD_KP         0.8f     /* MIT 位置增益 (范围 0~500) */
#define RELOAD_KD         0.3f     /* MIT 速度阻尼 (范围 0~5) */
#define RELOAD_FULL_TURN_RAD  6.283185307f  /* 环绕: 一圈 360° = 2π rad */


uint16_t Servo_order = 1;
uint16_t Ele_order = 1;
uint8_t  Reload_Done = 0;
static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;
static float         reload_target_pos = 0.0f;  /* 累计目标位置 (rad), 相对上电零点 */
/**
 * @brief 换弹机构初始化: 使能 6220 电机, 舵机回待机角
 */
void Gimbal_Init(void)
{
    G6220_Enable();          /* 使能成功后电机指示灯由红变绿 */
  
    reload_target_pos = 0.0f;
    G6220_Set_Rate();
    ServoSetAngle(&htim1, TIM_CHANNEL_1, RELOAD_SERVO_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_2, RELOAD_SERVO_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_3, RELOAD_SERVO_IDLE_ANGLE);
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
static void Reload_Rotate_Step(void)
{
    reload_target_pos += RELOAD_STEP_DEG;             /* 目标 +60° */

    G6220s_Row.outPosition = reload_target_pos;
}

/**
 * @brief 换弹流程 (非阻塞, 需周期调用)
 *
 * @note  拉弓到位 (draw_phase == DRAW_RESET) 时开始换弹: 当前舵机推出 -> 停留
 *        RELOAD_SERVO_WAIT_MS -> 回位 -> 推进换弹序号。
 *        完成后置 Reload_Done=1, 由 Shoot() 与 Draw_Done 一起判定就绪。
 */
void Reload(void)
{
    switch (reload_phase)
    {
    case RELOAD_IDLE:
        if (draw_phase == DRAW_RESET && !Reload_Done)   /* 拉弓到位, 开始换弹 */
        {
            Reload_Rotate_Step();
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), SERVO_RELOAD_ANGLE);
            HAL_GPIO_TogglePin(GPIOB, ReloadEleGPIO(Ele_order));
            
            reload_tick  = HAL_GetTick();
            reload_phase = RELOAD_WAIT;
        }
        break;

    case RELOAD_WAIT:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_SERVO_WAIT_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), RELOAD_SERVO_IDLE_ANGLE);
            
            Servo_order++;
            Ele_order++;
            if (Servo_order > 3)
            {
                Servo_order = 1;
            }
            if (Ele_order > 3)
            {
                Ele_order = 1;
            }
            Reload_Rotate_Step();
            Reload_Done = 1;   /* 换弹完成 */
            reload_phase = RELOAD_IDLE;
        }
        break;
    }
}
