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


// MIT 前馈力矩
// 控制周期
#define TQ_DT            0.002f    // 控制周期 (s), 对应 Task_RobotControl 的 2ms

// 积分分量
#define TQ_KI            20.0f     // 积分增益 (映射值 / (rad·s))
#define TQ_INT_LIMIT     5.0f      // 积分器限幅 (rad·s), 抗饱和
#define TQ_INT_SEP       0.70f     // 积分分离阈值 (rad): |err| 超过它就不积分。
                                   // 换弹一步是 1.05 rad 的大阶跃, 阶跃期间必须停积分,
                                   // 否则积到天上, 到位后会冲过头。

// 重力补偿
#define D_W_KG  0.15f      // 单镖体重量 (kg)
#define L_M    0.2f      // 单镖体质心距旋转轴距离 (m)
#define G      9.81f

// N·m -> MIT 力矩映射值
// MIT 的 t_ff 是归一化值: -G6220_T_MAX ~ +G6220_T_MAX (±200) 对应电机手册的
// ±T_MAX_NM。所以 1 个映射值 = T_MAX_NM/200 N·m, 换算系数 = 200 / T_MAX_NM。
// 手册: 峰值 2.7 N·m, 额定 1.3 N·m。MIT 映射用的是满量程(峰值);
// 若实测补偿量明显偏大一倍, 说明固件用的是额定值, 把 2.7f 改成 1.3f。
#define G6220_T_MAX_NM   2.7f
#define TQ_NM_TO_UNIT    6.5f  


#define PI 3.14159265358979323846f


uint16_t Servo_order = 1;
uint16_t Ele_order = 1;
uint8_t  Reload_Done = 0;
uint8_t  Left_num    = 3;   // 当前通电的电磁铁数量




volatile uint8_t reload_debug = 0;   // 1 = 仅调试 6220: 只跑 G6220_Debug, 不跑换弹/拉弓
                                     // volatile: 保证每周期从内存重读, 调试器可在线改


static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;
static float         reload_target_pos = 0.0f;  // 累计目标位置 (rad), 相对上电零点
static uint8_t       reload_times     = 0;      // 已完成的换弹次数 (0..RELOAD_ADVANCE_TIMES)
static uint8_t       reload_zeroDrawn = 0;      // 反转回零后是否已请求拉弓
static uint8_t       boot_zero_armed  = 0;      // 上电归零: 是否已从实际角接管目标
static uint8_t       boot_zero_done   = 0;      // 上电归零: 斜坡是否已走完
/**
 * @brief 换弹机构初始化: 使能 6220 电机, 舵机回待机角
 */
void Gimbal_Init(void)
{
    G6220_Enable();
  
    reload_target_pos = 0.0f;
    G6220_Set_Rate();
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
 * @brief 写入 MIT 控制输出 (位置用弧度, 与 G6220_setParameter 口径一致)
 */
void G6220_Set_Rate(void)
{
    G6220s_Row.outPosition = reload_target_pos;   // 初始为 0, 由 Reload_Rotate_Step 累加
    G6220s_Row.outSpeed    = 0.0f;
    G6220s_Row.outKp       = RELOAD_KP;
    G6220s_Row.outKd       = RELOAD_KD;
    G6220s_Row.outTorque   = 0.0f;
}

/**
 * @brief 上电归零 (非阻塞, 需在控制循环里每 2ms 调一次, 放在 setParameter 之前)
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

    // 与 RELOAD_TO_ZERO 同一斜坡步长/速度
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
        G6220_Set_Rate();     // 恢复换弹增益 (与第四次发射后回零收尾一致)
        boot_zero_done = 1;
    }
}

// G6220_TorqueCalc: 实时解算 MIT 前馈力矩 (t_ff)
//
// 输出 = 积分分量 + 重力补偿分量
// 积分分量: Ki·∫e       MIT 只有 PD + 前馈, 没有 I, 变负载下位置必有静差,
// 这一项在 MCU 侧补上积分(即"给 MIT 加 PI 项")。
//
// 【单位】写入 G6220s_Row.outTorque 的是 MIT 的力矩映射值
// (G6220_T_MIN ~ G6220_T_MAX, ±200), 不是 N·m。
// 重力项要先经 TQ_NM_TO_UNIT 换算, 该系数必须实测标定。
//
// 【调用】每控制周期 (2ms) 调一次, 保证积分的 dt 与 TQ_DT 一致,
// 放在 G6220_setParameter() 之前。


/**
 * @brief 实时计算给 6220 发送的前馈力矩 (MIT 的 t_ff)
 *
 * @note  分量①: Ki·∫e, 带积分分离与限幅, 消除位置静差
 */
void G6220_TorqueCalc(void)
{

    static float integ = 0.0f;   // 积分累加器 (rad·s), 仅本函数内部使用
    // Left_num: 通电电磁铁数 = 还在吸住的镖数, 由 Gimbal_Init/换弹流程/调试函数维护
    // 1) 积分分量
    // float err = G6220s_Row.outPosition - G6220s_Row.realAngle;   // 位置误差 (rad)

    // if (fabsf(err) > TQ_INT_SEP)
    // {
    // integ = 0.0f;            // 大阶跃 (换弹一步 1.05 rad): 清积分, 防止绕死
    // }
    // else
    // {
    // integ += err * TQ_DT;
    // if (integ >  TQ_INT_LIMIT) integ =  TQ_INT_LIMIT;
    // if (integ < -TQ_INT_LIMIT) integ = -TQ_INT_LIMIT;
    // }

    float t_integ = TQ_KI * integ;

    // 2) 重力补偿分量
    float theta = G6220s_Row.realAngle;   // 机构实际角 (rad)
    float t_grav_nm = (Left_num >= 3 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta - PI/3)
                    + (Left_num >= 2 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta - PI)
                    + (Left_num >= 2 ? 1.0f : 0.0f) * D_W_KG * L_M * G * sinf(theta + PI/3)
                    + (Left_num == 1 ? 1.0f : 0.0f) * 0.1f;   
    float t_grav = t_grav_nm * TQ_NM_TO_UNIT;

    // 3) 合成 + 限幅
    float t_ff = t_integ + t_grav;

    // 必须夹紧: G6220_Motor.c 的 float_to_uint 不做 clamp,
    // 越界会在 uint12 里回绕成反向大力矩, 电机会猛冲
    if (t_ff > G6220_T_MAX) t_ff = G6220_T_MAX;
    if (t_ff < G6220_T_MIN) t_ff = G6220_T_MIN;

    G6220s_Row.outTorque = t_ff;
}

// 换弹序号 -> TIM1 通道映射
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
    reload_target_pos += RELOAD_STEP_DEG;             // 目标 +60° (逆时针)

    G6220s_Row.outPosition = reload_target_pos;
}

/**
 * @brief 换弹回退一步
 */
void Reload_Rotate_Back_Step(void)
{
    reload_target_pos -= RELOAD_STEP_DEG;             // 目标 -60° (顺时针)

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
    reload_target_pos = 0.0f;   // 归零
    G6220s_Row.outPosition = reload_target_pos;
}
/**
 * @brief 换弹流程 (非阻塞, 需周期调用)
 *
 * @note  拉弓到位 (draw_phase == DRAW_RESET) 时开始换弹: 当前舵机推出 -> 停留
 *        RELOAD_SERVO_WAIT_MS -> 回位 -> 推进换弹序号。
 *        完成后置 Reload_Done=1, 由 Shoot() 与 Draw_Done 一起判定就绪。
 *        旋转行程见文件头 RELOAD_ADVANCE_TIMES: 第 1/2 次各逆时针 120°,
 *        第 3 次逆时针 60° 后舵机3 收回再顺时针 60° 退回, 第 4 次发射后顺时针 240° 回零。
 */
void Reload(void)
{
    switch (reload_phase)
    {
    case RELOAD_IDLE:
        if (draw_phase == DRAW_RESET && !Reload_Done)   // 拉弓到位, 开始换弹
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
 *         - s1 上拨 (上升沿): 目标 +60°, 并按次数断开电磁铁:
 *           第 2/4/6 次分别断 1/2/3 号; 第 7 次起 三路电磁铁重新上电、6220 斜坡归零、计数清零。
 *         - s1 下拨 (下降沿): 目标 -60° (手动回退, 不影响计数)。
 *         - s2 上拨 (上升沿): 把当前位置保存为零点, 累计目标同步清零。
 */
void G6220_Debug(void)
{
    static uint8_t up_count = 0;
    static uint8_t zeroing  = 0;
    static uint8_t s2_last = RC_SW_UP;
    static uint8_t s1_last = RC_SW_UP;

    if (RC_CtrlData.rc.s2 == RC_SW_UP && s2_last != RC_SW_UP)
    {
        G6220_Save_Pos_Zero();
        G6220s_Row.outPosition = 0.0f;
    }
    s2_last = RC_CtrlData.rc.s2;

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
