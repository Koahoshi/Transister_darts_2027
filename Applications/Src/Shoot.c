#include "Shoot.h"

/* 发射舵机 (TIM1 CH4) 参数 */

#define SHOOT_SERVO_FIRE_ANGLE  90   /* 发射角度 (扳机按下) */

/**
 * @brief 发射控制: 检测 VT13 扳机, 按下时控制 TIM1 CH4 舵机旋转
 *
 * @note  本函数需被周期调用 (建议 2ms 控制周期)。扳机状态来自
 *        DJI_VT13_Data.trigger, 由 DJI_VT13_Handle() 解析更新。
 *        按下瞬间舵机转到发射角度, 松开瞬间回到待机角度。
 */
void Shoot(void)
{
    static uint8_t last_trigger = 0;   /* 上一次扳机状态, 用于边沿检测 */

    uint8_t trigger = DJI_VT13_Data.trigger;

    /* 扳机按下上升沿 -> 舵机转到发射角度 */
    if (trigger == 1 && last_trigger == 0)
    {
        ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
    }

    last_trigger = trigger;
}
