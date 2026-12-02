#include "Reload.h"
#include "Servo.h"
#include "Draw.h"

#define RELOAD_SERVO1_IDLE_ANGLE  128    
#define RELOAD_SERVO2_IDLE_ANGLE  123
#define RELOAD_SERVO3_IDLE_ANGLE  123   
#define SERVO_RELOAD_ANGLE        55   // 换弹舵机放下角度
#define SERVO_RELOAD_DONE_ANGLE   90    // 换弹舵机伸出角度
#define RELOAD_G6220_MOVE_MS     3000  // 6220旋转和舵机收回时刻
#define RELOAD_SERVO_OUT_MS     2500  // 舵机伸出时刻
#define RELOAD_ELE_DOWN_MS       2000  // 电磁铁下电时刻
#define RELOAD_SERVO_MOVE_MS     1500  // 放镖时刻
#define RELOAD_STEP_DEG   1.04719f    // 一步 ≈ 60° (弧度)
#define RELOAD_KP         1.3f     // MIT 位置增益 (范围 0~500)
#define RELOAD_KD         0.27f     // MIT 速度阻尼 (范围 0~5)
#define RELOAD_TO_ZERO_KP 0.5f
#define RELOAD_TO_ZERO_KD 0.1f

// 回零斜坡，第四次发射后顺时针 240° 回到零点

#define RELOAD_TO_ZERO_SPEED   2.0f                            // rad/s
#define RELOAD_TO_ZERO_STEP    (RELOAD_TO_ZERO_SPEED / 500.0f) // 每周期步长 (控制周期 2ms = 500Hz)

#define RELOAD_REACH_ERR 0.015f // 到位判断误差弧度

#define DART_TOTAL_NUM  3


// ---- MIT 前馈力矩 ----
// ---- 6220 外置串级 PID (位置 -> 速度 -> 力矩) ----
// 单位: 角度 rad, 速度 rad/s, 力矩 N·m (MIT 量程 ±G6220_T_MAX)。
#define G6220_POS_KP         4.0f
#define G6220_POS_KD         0.0f
#define G6220_POS_KI         0.0f
#define G6220_POS_KF         0.0f
#define G6220_POS_MAXOUT     10.0f    // 外环目标速度上限 (rad/s)
#define G6220_POS_INTLIMIT   5.0f

#define G6220_SPD_KP         0.0135f
#define G6220_SPD_KD         0.0001f
#define G6220_SPD_KI         0.00007f                      
#define G6220_SPD_KF         0.0f  
#define G6220_SPD_MAXOUT     (G6220_T_MAX)   // 内环力矩上限 (N·m)
#define G6220_SPD_INTLIMIT   4.0f

// 速度反馈一阶卡尔曼 Q/R: R 越大越平滑, 滞后也越大 (500Hz 下 R=10 约 7ms 时间常数)
#define G6220_SPD_KALMAN_Q   1.0f
#define G6220_SPD_KALMAN_R   2.0f

// ---- 重力补偿 ----
#define D_W_KG  0.10f      // 单镖体重量 (kg)
#define L_M    0.1f      // 单镖体质心距旋转轴距离 (m)
#define G      9.81f

#define TQ_NM_TO_UNIT    1.0f  


#define PI 3.14159265358979323846f


uint16_t Servo_order = 1;
uint16_t Ele_order = 1;
uint8_t  Reload_Done = 0;
uint8_t  Left_num    = 3;   // 当前通电的电磁铁数量




volatile uint8_t reload_debug = 1;   // 1 = 仅调试 6220


static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;
static float         reload_target_pos = 0.0f;  // 累计目标位置 (rad), 相对上电零点
static uint8_t       reload_times     = 0;      // 已完成的换弹次数
static uint8_t       reload_zeroDrawn = 0;      // 反转回零后是否已请求拉弓
static uint8_t       boot_zero_armed  = 0;      // 上电归零: 是否已从实际角接管目标
static uint8_t       boot_zero_done   = 0;      // 上电归零: 斜坡是否已走完

// 6220 外置串级 PID 位置环输出目标速度, 速度环输出力矩
static pid_advanced_t G6220_PosPID;
static pid_advanced_t G6220_SpdPID;

// 6220 速度反馈一阶卡尔曼滤波器
static One_Kalman_t G6220_SpeedKalman;
float G6220_SpeedFilt = 0.0f;   // 滤波后速度 (rad/s), Ozone 观察用
/**
 * @brief 换弹机构初始化: 使能 6220 电机, 舵机回待机角
 */
void Gimbal_Init(void)
{
    G6220_Enable();
  
    reload_target_pos = 0.0f;
    G6220_Set_Rate();

    // 6220 外置串级 PID: 位置环(rad -> rad/s) + 速度环(rad/s -> N·m)
    PID_Advanced_Init(&G6220_PosPID,
                      G6220_POS_KP, G6220_POS_KD, G6220_POS_KI, G6220_POS_KF,
                      G6220_POS_MAXOUT, G6220_POS_INTLIMIT);
    PID_Advanced_Init(&G6220_SpdPID,
                      G6220_SPD_KP, G6220_SPD_KD, G6220_SPD_KI, G6220_SPD_KF,
                      G6220_SPD_MAXOUT, G6220_SPD_INTLIMIT);

    // 速度反馈一阶卡尔曼滤波器
    One_Kalman_Create(&G6220_SpeedKalman, G6220_SPD_KALMAN_Q, G6220_SPD_KALMAN_R);
    ServoSetAngle(&htim1, TIM_CHANNEL_1, RELOAD_SERVO1_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_2, RELOAD_SERVO2_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_3, RELOAD_SERVO3_IDLE_ANGLE);
    ServoSetAngle(&htim1, TIM_CHANNEL_4, 0);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    Left_num   = 3;

}

/**
 * @brief 写入 MIT 控制输出 位置用弧度
 */
void G6220_Set_Rate(void)
{
    G6220s_Row.outPosition = reload_target_pos;
    G6220s_Row.outSpeed    = 0.0f;
    G6220s_Row.outKp       = RELOAD_KP;
    G6220s_Row.outKd       = RELOAD_KD;
    G6220s_Row.outTorque   = 0.0f;
}

/**
 * @brief 上电归零
 */
void G6220_BootZero(void)
{
    if (boot_zero_done)
    {
        return;
    }

    if (!boot_zero_armed)
    {
        // 必须先收到至少一帧反馈, realAngle 才是真实位置 (默认值 0 会造成假归零)。
        // InfoUpdateFlag 在 G6220_getInfo 里置 1 后不再清除, 正好当"已收到反馈"用。
        if (!G6220s_Row.InfoUpdateFlag)
        {
            return;
        }
        boot_zero_armed      = 1;
        reload_target_pos    = G6220s_Row.realAngle;
        G6220s_Row.outKp     = RELOAD_TO_ZERO_KP;
        G6220s_Row.outKd     = RELOAD_TO_ZERO_KD;
        G6220s_Row.outSpeed  = 0.0f;
        G6220s_Row.outTorque = 0.0f;
    }

    if (reload_target_pos > 0.0f)
    {
        reload_target_pos -= RELOAD_TO_ZERO_STEP;
        if (reload_target_pos < 0.0f) reload_target_pos = 0.0f;
    }
    else if (reload_target_pos < 0.0f)
    {
        reload_target_pos += RELOAD_TO_ZERO_STEP;
        if (reload_target_pos > 0.0f) reload_target_pos = 0.0f;
    }

    G6220s_Row.outPosition = reload_target_pos;

    if (reload_target_pos == 0.0f)
    {
        G6220_To_Zero();      // 精确落到 0
        G6220_Set_Rate();     // 恢复换弹增益
        boot_zero_done = 1;
    }
}

/**
 * @brief 实时计算给 6220 发送的前馈力矩
 */
void G6220_TorqueCalc(void)
{
    // ==================== 1) 外置串级 PID ====================
    // 单位: 角度 rad, 速度 rad/s, 力矩 N·m。
    G6220s_Row.targetSpeed = PID_Advanced_Calc(&G6220_PosPID,
                                               G6220s_Row.outPosition,   // 目标角 (rad)
                                               G6220s_Row.realAngle);    // 实际角 (rad)

    if (G6220s_Row.targetSpeed >  G6220_POS_MAXOUT) G6220s_Row.targetSpeed =  G6220_POS_MAXOUT;
    if (G6220s_Row.targetSpeed < -G6220_POS_MAXOUT) G6220s_Row.targetSpeed = -G6220_POS_MAXOUT;

    // 速度反馈先过一阶卡尔曼, 再进内环
    //G6220_SpeedFilt = One_Kalman_Filter(&G6220_SpeedKalman, G6220s_Row.realSpeed);
    //float speedDebug = 2.0f;
    float t_pid = PID_Advanced_Calc(&G6220_SpdPID,
                                   G6220s_Row.targetSpeed,
                                   G6220s_Row.realSpeed);

    //float t_pid = PID_Advanced_Calc(&G6220_SpdPID,
    //                                speedDebug,
    //                                G6220s_Row.realSpeed);
    // ==================== 2) 重力补偿分量 ====================
    // float theta = G6220s_Row.realAngle;   // 机构实际角 (rad)
    // float t_grav_nm = (Left_num >= 3 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta - PI/3)
    //                 + (Left_num >= 2 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta - PI)
    //                 + (Left_num >= 2 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta + PI/3)
    //                 + (Left_num == 1 ? 1.0f : 0.0f) * 0.1f;
    // float t_grav = t_grav_nm * TQ_NM_TO_UNIT;

    // ==================== 3) 合成 + 限幅 ====================
    float t_ff = t_pid;

    if (t_ff > G6220_T_MAX) t_ff = G6220_T_MAX;
    if (t_ff < G6220_T_MIN) t_ff = G6220_T_MIN;

    G6220s_Row.outTorque = t_ff;

    G6220s_Row.outKp = 0.0f;
    G6220s_Row.outKd = 0.0f;
}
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
 * @brief 换弹旋转一步
 */
void Reload_Rotate_Step(void)
{
    reload_target_pos += RELOAD_STEP_DEG;

    G6220s_Row.outPosition = reload_target_pos;
}

/**
 * @brief 换弹回退一步
 */
void Reload_Rotate_Back_Step(void)
{
    reload_target_pos -= RELOAD_STEP_DEG;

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
    reload_target_pos = 0.0f;
    G6220s_Row.outPosition = reload_target_pos;
}
/**
 * @brief 换弹流程
 */
void Reload(void)
{
    switch (reload_phase)
    {
    case RELOAD_IDLE:
        if (draw_phase == DRAW_RESET && !Reload_Done)
        {
            if (reload_times < DART_TOTAL_NUM)
            {
                G6220s_Row.outKp = RELOAD_KP;
                G6220s_Row.outKd = RELOAD_KD;
                Reload_Rotate_Step();
                reload_phase = RELOAD_MOVE;
            }
            else
            {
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
            reload_phase = RELOAD_SERVO_MOVE;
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
            if (Left_num > 0) Left_num--;
            reload_phase = RELOAD_SERVO_DONE;
        }
        break;
    case RELOAD_SERVO_DONE:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_SERVO_OUT_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), ReloadServoAngle(Servo_order) - SERVO_RELOAD_DONE_ANGLE);
            reload_phase = RELOAD_WAIT;
        }
        break;

    case RELOAD_WAIT:
        if ((HAL_GetTick() - reload_tick) >= RELOAD_G6220_MOVE_MS)
        {
            ServoSetAngle(&htim1, ReloadServoChannel(Servo_order), ReloadServoAngle(Servo_order));
            reload_times++;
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

            G6220s_Row.outKp = RELOAD_KP;
            G6220s_Row.outKd = RELOAD_KD;

            if (reload_times >= DART_TOTAL_NUM)
            {
                Reload_Rotate_Back_Step();
            }
            else
            {
                Reload_Rotate_Step();
            }

            Reload_Done  = 1;
            reload_phase = RELOAD_IDLE;
        }
        break;

    case RELOAD_TO_ZERO:
        if (!reload_zeroDrawn)
        {
            // 斜坡逼近零点: 目标每周期只降一点, 速度由 RELOAD_TO_ZERO_SPEED 决定
            reload_target_pos -= RELOAD_TO_ZERO_STEP;
            if (reload_target_pos > 0.0f)
            {
                G6220s_Row.outPosition = reload_target_pos;
                break;
            }

            G6220_To_Zero();
            G6220_Set_Rate();
            reload_zeroDrawn = 1;
        }
        else if (Draw_Done)
        {
            reload_times = 0;
            Reload_Done  = 1;
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_12);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_13);
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
            Left_num = 3;
            reload_phase = RELOAD_IDLE;
        }
        break;
    }
}

// 调试: 摇杆点动 + 保存零点

/**
 * @brief 调试模式 ch0 增量系数
 * @note  
 *        0.00002f -> 满杆约 10.2 rad/s
 */
#define G6220_DEBUG_CH0_RATIO   0.000005f


#define G6220_ZERO_RAMP_STEP    (2.0f / 500.0f)// 调试模式斜坡归零速度

/**
 * @brief  G6220 调试函数 (步进 + 按次数断电磁铁 + 斜坡归零)
 *
 * @note
 *         - ch1 推杆: 增量累加目标位置 (点动), 松手停住。
 *         - s1 上拨 (上升沿): 目标 +60°, 并按次数断开电磁铁:
 *           第 2/4/6 次分别断 1/2/3 号; 第 7 次起 三路电磁铁重新上电、6220 斜坡归零、计数清零。
 *         - s1 下拨 (下降沿): 目标 -60° (手动回退, 不影响计数)。
 *         - s2 上拨 (上升沿): 把当前位置保存为零点, 累计目标同步清零。
 */
void G6220_Debug(void)
{
    static uint8_t up_count = 0;
    static uint8_t zeroing  = 0;
    //static uint8_t s2_last = RC_SW_UP;
    static uint8_t s1_last = RC_SW_UP;

    // if (RC_CtrlData.rc.s2 == RC_SW_UP && s2_last != RC_SW_UP)
    // {
    //     G6220_Save_Pos_Zero();
    //     G6220s_Row.outPosition = 0.0f;
    // }
    // s2_last = RC_CtrlData.rc.s2;

    // ch0 推杆点动: 增量累加目标位置 (ch0 在 DT7 里已做过 ±10 死区)
    if (!zeroing)
    {
        G6220s_Row.outPosition += (float)RC_CtrlData.rc.ch1 * G6220_DEBUG_CH0_RATIO;
    }

    if (!zeroing && RC_CtrlData.rc.s1 == RC_SW_UP && s1_last != RC_SW_UP)
    {
        up_count++;

        if (up_count > 6)
        {
            up_count   = 0;
            zeroing    = 1;
            Left_num = 3;
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_SET);
        }
        else
        {
            G6220s_Row.outPosition += 1.0472f;
            if (up_count == 2)
            {
                Left_num = 2;
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);   // 断 1 号电磁铁
            }
            else if (up_count == 4)
            {
                Left_num = 1;
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);   // 断 2 号电磁铁
            }
            else if (up_count == 6)
            {
                Left_num = 0;
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);   // 断 3 号电磁铁
            }
        }
    }
    if (!zeroing && RC_CtrlData.rc.s1 == RC_SW_DOWN && s1_last != RC_SW_DOWN)
    {
        G6220s_Row.outPosition -= 1.0472f;
    }
    s1_last = RC_CtrlData.rc.s1;

    // 斜坡归零
    if (zeroing)
    {
        if (G6220s_Row.outPosition > 0.0f)
        {
            G6220s_Row.outPosition -= G6220_ZERO_RAMP_STEP;
            if (G6220s_Row.outPosition < 0.0f) G6220s_Row.outPosition = 0.0f;
        }
        else if (G6220s_Row.outPosition < 0.0f)
        {
            G6220s_Row.outPosition += G6220_ZERO_RAMP_STEP;
            if (G6220s_Row.outPosition > 0.0f) G6220s_Row.outPosition = 0.0f;
        }

        if (G6220s_Row.outPosition == 0.0f)
        {
            G6220_To_Zero();                               // 精确落到 0, 同时清 reload_target_pos
            zeroing = 0;
        }
    }

    // 夹紧在 MIT 位置量程内
    if (G6220s_Row.outPosition > G6220_P_MAX) G6220s_Row.outPosition = G6220_P_MAX;
    if (G6220s_Row.outPosition < G6220_P_MIN) G6220s_Row.outPosition = G6220_P_MIN;
}
