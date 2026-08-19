#include "Shoot.h"

/* 发射舵机 (TIM1 CH4) 参数 */
#define SHOOT_SERVO_FIRE_ANGLE  90    /* 发射角度 (扳机按下) */
#define SHOOT_HOLD_MS           2000  /* 发射后保持时间 (非阻塞) */

uint8_t Shoot_State = 1;   /* 1=就绪可发射, 0=换弹中 */
static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;

/**
 * @brief 发射控制 (非阻塞, 需周期调用)
 *
 * @note  检测 VT13 扳机按下 -> TIM1 CH4 舵机转到发射角度,
 *        保持 SHOOT_HOLD_MS 后请求换弹, 换弹完成后恢复就绪。
 *        全程无阻塞延时, 期间可正常执行其它任务。
 */
void Shoot(void)
{
    switch (shoot_phase)
    {
    case SHOOT_IDLE:
        if (Shoot_State == 1 && RC_CtrlData.rc.s1 == RC_SW_UP)
        {
            ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
            shoot_tick  = HAL_GetTick();
            shoot_phase = SHOOT_HOLD;
        }
        break;

    case SHOOT_HOLD:
        if ((HAL_GetTick() - shoot_tick) >= SHOOT_HOLD_MS)
        {
            Shoot_State = 0;   /* 请求换弹 */
            shoot_phase = SHOOT_RELOADING;
        }
        break;

    case SHOOT_RELOADING:
        Reload();                 /* 非阻塞步进换弹 */
        if (Shoot_State == 1)     /* 换弹完成, 恢复就绪 */
        {
            shoot_phase = SHOOT_IDLE;
        }
        break;
    }
}
