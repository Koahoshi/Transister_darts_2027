#include "Shoot.h"
#include "Draw.h"

/* 发射舵机 (TIM1 CH4) 参数 */
#define SHOOT_SERVO_FIRE_ANGLE  60    /* 发射角度 (扳机按下) */
#define SHOOT_HOLD_MS           500  /* 发射后保持时间 (非阻塞) */

uint8_t Shoot_State = 1;   /* 1=就绪可发射, 0=换弹中 */
static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;
static uint8_t      last_s1     = RC_SW_UP;   

/**
 * @brief 发射控制 (非阻塞, 需周期调用)
 *
 * @note  
 */

void Shoot(void)
{
    switch (shoot_phase)
    {
    case SHOOT_IDLE:
        /* 上升沿触发: s1 从非上挡跳到上挡的那一帧才发射, 按住不连发 */
        if (RC_CtrlData.rc.s1 == RC_SW_UP && last_s1 != RC_SW_UP)
        {
            if (Shoot_State == 1)
            {
                ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
                Draw_Done   = 0;               /* 新一轮: 清除完成标志 */
                Reload_Done = 0;
                shoot_tick  = HAL_GetTick();
                shoot_phase = SHOOT_HOLD;
            }
        }
        break;

    case SHOOT_HOLD:
        if ((HAL_GetTick() - shoot_tick) >= SHOOT_HOLD_MS)
        {
            Shoot_State = 0;               /* 进入拉弓/换弹序列 */
            ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);
            shoot_phase = SHOOT_RELOADING;
            
        }
        break;

    case SHOOT_DRAW_BACK:
        Draw();                            /* 拉弓: IDLE -> BACK, 到位 -> RESET */
        if (draw_phase == DRAW_RESET)      /* 拉弓完成, 换弹 + 复位并行 */
        {
            
            shoot_phase = SHOOT_RELOADING;
        }
        break;

    case SHOOT_RELOADING:
        Reload();
        //Draw(); 
        //if (Reload_Done && Draw_Done) 
        //if (Draw_Done) 
        if (Reload_Done) 
        {
            
            Shoot_State = 1;               /* 恢复就绪 */
            shoot_phase = SHOOT_IDLE;
        }
        break;
    }

    /* 每帧记录当前 s1, 供下一帧上升沿判定 (全程跟踪, 不遗漏忙碌期间的拨杆) */
    last_s1 = RC_CtrlData.rc.s1;
}
