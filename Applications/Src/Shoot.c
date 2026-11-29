#include "Shoot.h"


#define SHOOT_HOLD_MS           1500

uint8_t Shoot_State = 1;
static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;
static uint8_t      last_s1     = RC_SW_UP;

//卸弓
#define DESHOOT_TRIGGER_HOLD_MS  800

static DeShootPhase_t deshoot_phase = DESHOOT_IDLE;
static uint32_t       deshoot_tick  = 0;
static uint8_t        deshoot_req   = 0;

/**
 * @brief 请求卸一次弓
 */
void De_Shoot_Request(void)
{
    deshoot_req = 1;
}

/**
 * @brief 卸弓 (非阻塞, 需周期调用)
 */
void De_Shoot(void)
{
    switch (deshoot_phase)
    {
    case DESHOOT_IDLE:
        if (deshoot_req && Shoot_State == 1 && draw_phase == DRAW_IDLE)
        {
            deshoot_req   = 0;
            deshoot_phase = DESHOOT_DRAW;
        }
        break;

    case DESHOOT_DRAW: 
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_ANGLE;
        M3508_Array[Draw_Right].targetAngle = DRAW_RIGHT_BACK_DIR * DRAW_ANGLE;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);   /* 2) 按下扳机 */
            deshoot_tick  = HAL_GetTick();
            deshoot_phase = DESHOOT_FIRE;
        }
        break;

    case DESHOOT_FIRE:
        if ((HAL_GetTick() - deshoot_tick) >= DESHOOT_TRIGGER_HOLD_MS)
        {
            deshoot_phase = DESHOOT_BACK;
        }
        break;

    case DESHOOT_BACK:
        M3508_Array[Draw_Left].targetAngle  = DRAW_LEFT_BACK_DIR  * DRAW_IDLE_ANGLE;
        M3508_Array[Draw_Right].targetAngle = DRAW_RIGHT_BACK_DIR * DRAW_IDLE_ANGLE;
        if (Draw_Reached(&M3508_Array[Draw_Left]) &&
            Draw_Reached(&M3508_Array[Draw_Right]))
        {
            ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);   /* 4) 舵机回位 */
            deshoot_phase = DESHOOT_IDLE;
        }
        break;
    }
}

/**
 * @brief 发射控制
 *
 * @note
 */

void Shoot(void)
{
    switch (shoot_phase)
    {
    case SHOOT_IDLE:
        if (RC_CtrlData.rc.s1 == RC_SW_UP && last_s1 != RC_SW_UP)
        {
            if (Shoot_State == 1)
            {
                ServoSetAngle(&htim1, TIM_CHANNEL_4, SHOOT_SERVO_FIRE_ANGLE);
                Draw_Done   = 0;
                Reload_Done = 0;
                shoot_tick  = HAL_GetTick();
                shoot_phase = SHOOT_HOLD;
            }
        }
        break;

    case SHOOT_HOLD:
        if ((HAL_GetTick() - shoot_tick) >= SHOOT_HOLD_MS)
        {
            Shoot_State = 0;
            shoot_phase = SHOOT_DRAW_BACK;

        }
        break;

    case SHOOT_DRAW_BACK:
        // Draw()
        if (draw_phase == DRAW_RESET) 
        {

            shoot_phase = SHOOT_RELOADING;
        }
        break;

    case SHOOT_RELOADING:
        Reload();
        if (Reload_Done && Draw_Done)
        //if (Draw_Done)
        //if (Reload_Done)
        {
            Shoot_State = 1;
            shoot_phase = SHOOT_IDLE;
        }
        break;
    }

    if (RC_CtrlData.rc.s1 == RC_SW_DOWN && last_s1 == RC_SW_MID)
    {
        De_Shoot_Request();
    }

    last_s1 = RC_CtrlData.rc.s1;
}
