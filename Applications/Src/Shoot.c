#include "Shoot.h"
#include "Draw.h"

/* 发射舵机 (TIM1 CH4) 参数 */
#define SHOOT_SERVO_FIRE_ANGLE  30    /* 发射角度 (扳机按下) */
#define SHOOT_HOLD_MS           2000  /* 发射后保持时间 (非阻塞) */

uint8_t Shoot_State = 1;   /* 1=就绪可发射, 0=换弹中 */
static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;

/**
 * @brief 发射控制 (非阻塞, 需周期调用)
 *
 * @note  检测 VT13 扳机按下 -> TIM1 CH4 舵机转到发射角度,
 *        保持 SHOOT_HOLD_MS 后进入拉弓 (drawback), 拉弓到位后
 *        换弹 (Reload) 与拉弓复位 (Draw reset) 并行, 两者都完成
 *        才恢复就绪。全程无阻塞延时。
 */
void Shoot(void)
{
    switch (shoot_phase)
    {
    case SHOOT_IDLE:
        if (Shoot_State == 1 && RC_CtrlData.rc.s1 == RC_SW_UP)
        {
            ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
            Draw_Done   = 0;               /* 新一轮: 清除完成标志 */
            Reload_Done = 0;
            shoot_tick  = HAL_GetTick();
            shoot_phase = SHOOT_HOLD;
        }
        break;

    case SHOOT_HOLD:
        if ((HAL_GetTick() - shoot_tick) >= SHOOT_HOLD_MS)
        {
            Shoot_State = 0;               /* 进入拉弓/换弹序列 */
            shoot_phase = SHOOT_DRAW_BACK;

        }
        break;

    case SHOOT_DRAW_BACK:
        Draw();                            /* 拉弓: IDLE -> BACK, 到位 -> RESET */
        if (draw_phase == DRAW_RESET)      /* 拉弓完成, 换弹 + 复位并行 */
        {
            ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);
            shoot_phase = SHOOT_RELOADING;
        }
        break;

    case SHOOT_RELOADING:
        Reload();                          /* 非阻塞步进换弹 */
        Draw();                            /* 非阻塞复位 */
        if (Reload_Done && Draw_Done)      /* 换弹与复位都完成 */
        {
            
            Shoot_State = 1;               /* 恢复就绪 */
            shoot_phase = SHOOT_IDLE;
        }
        break;
    }
}
