#include "Shoot.h"


/* 发射舵机 (TIM1 CH4) 参数 */
#define SHOOT_SERVO_FIRE_ANGLE  50    /* 发射角度 (扳机按下) */
#define SHOOT_HOLD_MS           1500  /* 发射后保持时间 (非阻塞) */

uint8_t Shoot_State = 1;   /* 1=就绪可发射, 0=换弹中 */
static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;
static uint8_t      last_s1     = RC_SW_UP;

/* ================================================================
 * 卸弓 (De_Shoot)
 * ================================================================ */
#define DESHOOT_TRIGGER_HOLD_MS  500   /* 扳机按下后保持时间 (ms) */

typedef enum
{
    DESHOOT_IDLE = 0,   /* 空闲, 等请求 */
    DESHOOT_DRAW,       /* 3508 走到满弓位 */
    DESHOOT_FIRE,       /* 舵机4 按下扳机并保持 */
    DESHOOT_BACK,       /* 3508 回到待机位 */
} DeShootPhase_t;

static DeShootPhase_t deshoot_phase = DESHOOT_IDLE;
static uint32_t       deshoot_tick  = 0;
static uint8_t        deshoot_req   = 0;   /* 由 De_Shoot_Request() 置 1, 一次请求跑一轮 */

/**
 * @brief 请求卸一次弓 (边沿式, 只跑一轮)
 */
void De_Shoot_Request(void)
{
    deshoot_req = 1;
}

/**
 * @brief 卸弓 (非阻塞, 需周期调用)
 *
 * @note  仅在 Shoot_State==1 (发射链路空闲) 且 draw 停在 DRAW_IDLE 时响应请求,
 *        避免和 Draw() 抢 M3508 的 targetAngle。流程:
 *          1) 3508 走到满弓位 (±DRAW_ANGLE)
 *          2) 舵机4 按下扳机 (SHOOT_SERVO_FIRE_ANGLE), 保持 DESHOOT_TRIGGER_HOLD_MS
 *          3) 3508 回到待机位 (±DRAW_IDLE_ANGLE)
 *          4) 舵机4 回位 (0)
 *        本函数只改 targetAngle, 电流仍由 Robot_Control 里的 Draw_CascadeCtrl 统一算,
 *        所以必须放在 Draw() 之后调用。
 */
void De_Shoot(void)
{
    switch (deshoot_phase)
    {
    case DESHOOT_IDLE:
        if (deshoot_req && Shoot_State == 1 && draw_phase == DRAW_IDLE)
        {
            deshoot_req   = 0;
            deshoot_phase = DESHOOT_DRAW;   /* 下一周期开始推进 */
        }
        break;

    case DESHOOT_DRAW:   /* 1) 3508 到底 */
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

    case DESHOOT_FIRE:   /* 2) 扳机保持 */
        if ((HAL_GetTick() - deshoot_tick) >= DESHOOT_TRIGGER_HOLD_MS)
        {
            deshoot_phase = DESHOOT_BACK;
        }
        break;

    case DESHOOT_BACK:   /* 3) 3508 回位 */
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
                /* [临时] 扣扳机时上电待机动作可能还停在 DRAW_RESET:
                 * 不清回 DRAW_IDLE 的话, 那次复位完成会把 Draw_Done 重新置 1,
                 * 本轮拉弓就不会启动 → SHOOT_DRAW_BACK 永远等不到 DRAW_RESET,
                 * 第一次扣扳机后换弹流程不触发。
                 * 强制回空闲, 让本轮拉弓一定从 DRAW_BACK 完整走一遍。 */
                draw_phase  = DRAW_IDLE;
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
            shoot_phase = SHOOT_DRAW_BACK;

        }
        break;

    case SHOOT_DRAW_BACK:
        /* Draw() 状态机由 Robot_Control 统一周期调用, 这里只读 draw_phase */
        if (draw_phase == DRAW_RESET)      /* 拉弓完成, 换弹 + 复位并行 */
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

            Shoot_State = 1;               /* 恢复就绪 */
            shoot_phase = SHOOT_IDLE;
        }
        break;
    }

    /* s1 从 3(RC_SW_MID) 拨到 2(RC_SW_DOWN): 请求卸弓 (下降沿, 只触发一次) */
    if (RC_CtrlData.rc.s1 == RC_SW_DOWN && last_s1 == RC_SW_MID)
    {
        De_Shoot_Request();
    }

    /* 每帧记录当前 s1, 供下一帧上升沿判定 (全程跟踪, 不遗漏忙碌期间的拨杆) */
    last_s1 = RC_CtrlData.rc.s1;
}
