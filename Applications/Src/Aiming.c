#include "Aiming.h"
#include "SBUS.h"      /* 遥控器: 天地飞 ET07 (SBUS), 取代 DT7 */
#include "Collision.h"
#include "Protocol_UpperComputer.h"


/* ================================================================
 * Yaw轴高级PID实例定义 (在 pid.h 中已 extern 声明)
 * ================================================================ */
pid_advanced_t M6020s_YawOPID;       // Yaw 位置环(外环): 角度 -> 目标速度
pid_advanced_t M6020s_YawIPID;       // Yaw 速度环(内环): 速度 -> 电流
pid_advanced_t M6020s_Yaw_SpeedPID;  // (备用)

/* Yaw 速度反馈一阶卡尔曼滤波器 */
static One_Kalman_t Yaw_Speed_Kalman;

/* ================================================================
 * Pitch轴高级PID实例定义 (M2006 Pitch 俯仰电机)
 * ================================================================ */
pid_advanced_t M2006s_PitchOPID;       // Pitch 位置环(外环): 角度 -> 目标速度
pid_advanced_t M2006s_PitchIPID;       // Pitch 速度环(内环): 速度 -> 电流

/* ================================================================
 * 上电标零 (Aiming_SetZero) 状态
 * ================================================================ */
static pid_advanced_t Yaw_ZeroPID;     // Yaw 标零专用速度环
static pid_advanced_t Pitch_ZeroPID;   // Pitch 标零专用速度环
static uint8_t Yaw_ZeroHomed   = 0;    // Yaw 是否已撞到开关
static uint8_t Pitch_ZeroHomed = 0;    // Pitch 是否已撞到开关

uint8_t Aiming_ZeroDone = 0;           // 1 = 两轴上电标零完成

/**
 * @brief 有效位置: 相对标零零点的角度 (totalAngle 为绝对累计角)
 */
float Yaw_GetPos(void)
{
    return M6020s_Yaw.totalAngle - M6020s_Yaw.zeroAngle;
}

float Pitch_GetPos(void)
{
    return (float)M2006_Array[Pitch_Motor].totalAngle - (float)M2006_Array[Pitch_Motor].zeroAngle;
}

/* ================================================================
 * Yaw 串级双环控制参数
 * ================================================================ */
#define AIM_YAW_TARGET_ECD      0.0f   /* 上电后要转到的指定编码值(0~8191) */
#define AIM_YAW_WHEEL_SCALE     0.01f
     /* 摇杆->目标角度每周期增益(越小越慢) */
#define AIM_YAW_MAX_TARGET_INC  160.0f     /* 目标角每周期增量限幅(刻度, ≈300RPM, 防止目标超出电机最大转速) */

/* --- 外环: 位置环 (多圈角度 -> 目标速度) --- */
#define AIM_YAW_POS_KP          3.0f
#define AIM_YAW_POS_KI          0.0f
#define AIM_YAW_POS_KD          2.0f
#define AIM_YAW_POS_KF          0.0f   /* 多圈阶跃目标时禁用前馈, 避免大目标跳变尖峰 */
#define AIM_YAW_POS_MAXOUT      1500.0f   /* 外环输出硬限幅 = 目标速度上限(RPM) */
#define AIM_YAW_POS_INTLIMIT    800.0f    /* 外环积分限幅(RPM) */
#define AIM_YAW_SPD_LIMIT       1500.0f    /* 期望最大转速限幅(RPM), 显式夹目标速度 */

/* --- 内环: 速度环 (速度 -> 电流) --- */
#define AIM_YAW_SPD_KP          10.0f
#define AIM_YAW_SPD_KI          0.02f
#define AIM_YAW_SPD_KD          0.1f
#define AIM_YAW_SPD_KF          0.2f
#define AIM_YAW_SPD_MAXOUT      ((float)M6020_MaxOutput)  /* 内环输出限幅 = 电流上限 */
#define AIM_YAW_SPD_INTLIMIT    5000.0f

/* --- 速度反馈一阶卡尔曼滤波 (Q/R) --- */
#define AIM_YAW_SPD_KALMAN_Q    1.0f
#define AIM_YAW_SPD_KALMAN_R    50.0f

/* ================================================================
 * Pitch 串级双环控制参数 (M2006电机, 遥控器左摇杆)
 * ================================================================ */
#define AIM_PITCH_TARGET_ECD      0.0f   /* 上电后要转到的指定编码值(0~8191) */
#define AIM_PITCH_WHEEL_SCALE     2.0f  /* 摇杆->目标角度每周期增益(越小越慢) */
#define AIM_PITCH_MAX_TARGET_INC  800.0f  /* 目标角每周期增量限幅(刻度) */
#define AIM_PITCH_ECD_MAX         8191.0f /* M2006 编码器量程 0~8191 */
#define M2006_SENDID              0x1FF   

/* --- 外环: 位置环 (多圈角度 -> 目标速度) --- */
#define AIM_PITCH_POS_KP          0.2f
#define AIM_PITCH_POS_KI          0.0f
#define AIM_PITCH_POS_KD          0.1f
#define AIM_PITCH_POS_KF          0.0f   /* 多圈阶跃目标时禁用前馈, 避免大目标跳变尖峰 */
#define AIM_PITCH_POS_MAXOUT      4500.0f   /* 外环输出硬限幅 = 目标速度上限(RPM) */
#define AIM_PITCH_POS_INTLIMIT    800.0f    /* 外环积分限幅(RPM) */
#define AIM_PITCH_SPD_LIMIT       4500.0f    /* 期望最大转速限幅(RPM), 显式夹目标速度 */

/* --- 内环: 速度环 (速度 -> 电流) --- */
#define AIM_PITCH_SPD_KP          10.0f
#define AIM_PITCH_SPD_KI          0.02f
#define AIM_PITCH_SPD_KD          0.0f
#define AIM_PITCH_SPD_KF          0.0f
#define AIM_PITCH_SPD_MAXOUT      ((float)M2006_MaxOutput)  /* 内环输出限幅 = 电流上限 */
#define AIM_PITCH_SPD_INTLIMIT    5000.0f

/* 到位死区(编码器计数). 换算系数改大后按物理量同步放大, 保持与改系数前相同的到位窗口:
 *   Yaw  : 旧 10 计数 / (1000 × 819.2) ≈ 12.2 µrad
 *          → 12.2 µrad × (482.5 × 2048) ≈ 12 计数
 *   Pitch: 旧 10 计数 / 819.2 ≈ 12.2 µm
 *          → 12.2 µm × 73728 = 900 计数
 * 若要改物理精度, 直接按 计数 = 物理量 × 换算系数 重算:
 *   Yaw   = rad  × 482.5 × 2048
 *   Pitch = mm   × 73728
 */
#define AIM_YAW_REACH_ERR       60.0f   /* Yaw 位置环目标角误差死区(计数, ≈12.2 µrad) */
#define AIM_PITCH_REACH_ERR     900.0f  /* Pitch 位置环目标角误差死区(计数, ≈12.2 µm) */

/* ================================================================
 * 上电标零 (Aiming_SetZero) 参数
 * 两轴各自用速度环慢速顶向自己的微动开关, 开关触发瞬间把该轴当前位置
 * 记为零点 zeroAngle, 之后所有位置坐标都以该点为原点。
 * ================================================================ */

#define AIM_ZERO_YAW_SPD      1000.0f    /* Yaw 顶开关转速 (RPM), 慢速靠近避免硬冲击 */
#define AIM_ZERO_PITCH_SPD    3000.0f    /* Pitch 顶开关转速 (RPM) */
#define AIM_ZERO_YAW_DIR      (-1.0f)      /* Yaw 顶向开关的方向, 反了就翻符号 */
#define AIM_ZERO_PITCH_DIR    1.0f   /* Pitch 顶向开关的方向, 反了就翻符号 */
#define AIM_ZERO_CUR_LIMIT    10000.0f   /* 标零期间输出电流限幅 (低于正常 SPD_MAXOUT) */

/* 标零专用速度环 (独立于瞄准用的内环, 便于单独整定顶开关电流) */
#define AIM_ZERO_SPD_KP       2.0f
#define AIM_ZERO_SPD_KI       0.02f
#define AIM_ZERO_SPD_KD       0.1f
#define AIM_ZERO_SPD_KF       0.0f


void Aiming_Init(void)
{
    M6020_Fun.M6020_Reset(&M6020s_Yaw); // 复位Yaw电机
    M2006_Init();                        // 初始化Pitch(M2006)电机

    // 标零专用速度环
    PID_Advanced_Init(&Yaw_ZeroPID,
                      AIM_ZERO_SPD_KP, AIM_ZERO_SPD_KD, AIM_ZERO_SPD_KI, AIM_ZERO_SPD_KF,
                      AIM_ZERO_CUR_LIMIT, AIM_ZERO_CUR_LIMIT);

    PID_Advanced_Init(&Pitch_ZeroPID,
                      AIM_ZERO_SPD_KP, AIM_ZERO_SPD_KD, AIM_ZERO_SPD_KI, AIM_ZERO_SPD_KF,
                      AIM_ZERO_CUR_LIMIT, AIM_ZERO_CUR_LIMIT);

    // 标零状态复位 (Aiming_SetZero 会重新跑一遍)
    Yaw_ZeroHomed            = 0;
    Pitch_ZeroHomed          = 0;
    Aiming_ZeroDone          = 0;
    M6020s_Yaw.zeroAngle     = 0.0f;
    M2006_Array[Pitch_Motor].zeroAngle = 0;

    // 外环(位置环): 角度 -> 目标速度
    PID_Advanced_Init(&M6020s_YawOPID,
                      AIM_YAW_POS_KP, AIM_YAW_POS_KD, AIM_YAW_POS_KI, AIM_YAW_POS_KF,
                      AIM_YAW_POS_MAXOUT, AIM_YAW_POS_INTLIMIT);

    // 内环(速度环): 速度 -> 电流
    PID_Advanced_Init(&M6020s_YawIPID,
                      AIM_YAW_SPD_KP, AIM_YAW_SPD_KD, AIM_YAW_SPD_KI, AIM_YAW_SPD_KF,
                      AIM_YAW_SPD_MAXOUT, AIM_YAW_SPD_INTLIMIT);

    // 速度反馈一阶卡尔曼滤波器
    One_Kalman_Create(&Yaw_Speed_Kalman, AIM_YAW_SPD_KALMAN_Q, AIM_YAW_SPD_KALMAN_R);

    // Pitch 外环(位置环): 角度 -> 目标速度
    PID_Advanced_Init(&M2006s_PitchOPID,
                      AIM_PITCH_POS_KP, AIM_PITCH_POS_KD, AIM_PITCH_POS_KI, AIM_PITCH_POS_KF,
                      AIM_PITCH_POS_MAXOUT, AIM_PITCH_POS_INTLIMIT);

    // Pitch 内环(速度环): 速度 -> 电流
    PID_Advanced_Init(&M2006s_PitchIPID,
                      AIM_PITCH_SPD_KP, AIM_PITCH_SPD_KD, AIM_PITCH_SPD_KI, AIM_PITCH_SPD_KF,
                      AIM_PITCH_SPD_MAXOUT, AIM_PITCH_SPD_INTLIMIT);


}

/**
 * @brief 上电标零 (非阻塞, 需周期调用, 完成前不要跑正常瞄准)
 *
 * @note  两轴各自用速度环慢速顶向自己的微动开关 (Collision_Flag):
 *          Yaw  (M6020) -> COLLISION_YAW   (PF0)
 *          Pitch(M2006) -> COLLISION_PITCH (PF1)
 *        开关触发瞬间该轴停机并把当前位置记为零点 zeroAngle,
 *        电机已由 Collision_Handle 消抖, 这里直接用标志位。
 *
 *        M6020 是绝对编码器: 撞到后用 realAngle 重新对齐累计角 (清 turnCount),
 *        再把 totalAngle 和 zeroAngle 都设为 realAngle;
 *        M2006 不是绝对编码器, 累计角 totalAngle 是唯一可信位置, 只记零点不动它。
 *
 *        两轴都标定后清 PID 残留、置 Aiming_ZeroDone=1, 交棒给 Aiming_Yaw/Aiming_Pitch。
 *        本函数自己发 CAN 帧 (标零期间 Aiming_Yaw/Aiming_Pitch 不会被执行)。
 */
void Aiming_SetZero(void)
{
    if (Aiming_ZeroDone) return;

    /* ---------------- Yaw (M6020, 绝对编码器) ---------------- */
    if (!Yaw_ZeroHomed)
    {
        float out = PID_Advanced_Calc(&Yaw_ZeroPID,
                                      AIM_ZERO_YAW_SPD * AIM_ZERO_YAW_DIR,
                                      (float)M6020s_Yaw.realSpeed);
        if (out >  AIM_ZERO_CUR_LIMIT) out =  AIM_ZERO_CUR_LIMIT;
        if (out < -AIM_ZERO_CUR_LIMIT) out = -AIM_ZERO_CUR_LIMIT;
        M6020s_Yaw.outCurrent = (int16_t)out;

        if (Collision_Flag[COLLISION_YAW])
        {
            M6020s_Yaw.outCurrent = 0;                        /* 撞到立即停机 */
            M6020s_Yaw.turnCount  = 0;                        /* 绝对编码器: 用 realAngle 重新对齐 */
            M6020s_Yaw.totalAngle = (float)M6020s_Yaw.realAngle;
            M6020s_Yaw.zeroAngle  = (float)M6020s_Yaw.realAngle;
            Yaw_ZeroHomed         = 1;
        }
    }
    else
    {
        M6020s_Yaw.outCurrent = 0;                            /* 已标定: 停机保持 */
    }

    M6020_Fun.M6020_setVoltage(M6020s_Yaw.outCurrent, 0, 0, 0, CAN2_0x1ff_Tx_Data);
    CAN_SendData(CAN_SendHandle, &hcan2, CAN_ID_STD, M6020_SENDID, CAN2_0x1ff_Tx_Data);

    /* ---------------- Pitch (M2006, 非绝对编码器) ---------------- */
    if (!Pitch_ZeroHomed)
    {
        float out = PID_Advanced_Calc(&Pitch_ZeroPID,
                                      AIM_ZERO_PITCH_SPD * AIM_ZERO_PITCH_DIR,
                                      (float)M2006_Array[Pitch_Motor].realSpeed);
        if (out >  AIM_ZERO_CUR_LIMIT) out =  AIM_ZERO_CUR_LIMIT;
        if (out < -AIM_ZERO_CUR_LIMIT) out = -AIM_ZERO_CUR_LIMIT;
        M2006_Array[Pitch_Motor].outCurrent = (int16_t)out;

        if (Collision_Flag[COLLISION_PITCH])
        {
            M2006_Array[Pitch_Motor].outCurrent = 0;          /* 撞到立即停机 */
            M2006_Array[Pitch_Motor].zeroAngle  = M2006_Array[Pitch_Motor].totalAngle;
            Pitch_ZeroHomed = 1;
        }
    }
    else
    {
        M2006_Array[Pitch_Motor].outCurrent = 0;              /* 已标定: 停机保持 */
    }

    M2006_FUN.M2006_setCurrent(0, 0, M2006_Array[Pitch_Motor].outCurrent, 0, CAN1_0x1ff_Tx_Data);
    CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, M2006_SENDID, CAN1_0x1ff_Tx_Data);

    /* ---------------- 两轴都标定完成: 清 PID 残留, 交棒给正常瞄准 ---------------- */
    if (Yaw_ZeroHomed && Pitch_ZeroHomed)
    {
        PID_Advanced_Clear(&Yaw_ZeroPID);
        PID_Advanced_Clear(&Pitch_ZeroPID);
        PID_Advanced_Clear(&M6020s_YawOPID);
        PID_Advanced_Clear(&M6020s_YawIPID);
        PID_Advanced_Clear(&M2006s_PitchOPID);
        PID_Advanced_Clear(&M2006s_PitchIPID);
        Aiming_ZeroDone = 1;
    }
}

void Aiming_Yaw(void)
{
    // 多圈目标角: 首周期锁定当前 totalAngle 避免上电跳变, 之后由遥控器右摇杆增量累加(不再环绕)
    static float yaw_target = 0.0f;
    static uint8_t yaw_target_inited = 0;
    static float yaw_target_last = 0.0f;
    static float yaw_position = 0.0f;

    if (!yaw_target_inited)
    {
        yaw_target = Yaw_GetPos();   // 上电锁定当前位置(相对标零零点)
        yaw_target_inited = 1;
    }

    // 每周期目标角增量, 并限幅到电机最大转速以内
    float yaw_inc = (float)sbus_rx_data.yaw * AIM_YAW_WHEEL_SCALE;
    if (yaw_inc >  AIM_YAW_MAX_TARGET_INC) yaw_inc =  AIM_YAW_MAX_TARGET_INC;
    if (yaw_inc < -AIM_YAW_MAX_TARGET_INC) yaw_inc = -AIM_YAW_MAX_TARGET_INC;
    yaw_target += yaw_inc;
    yaw_position = Yaw_GetPos();
    // 上位机有效数据(第一帧CRC通过0xCD)到达前, 保持上电锁定当前位置, 避免跳零
    if (UpperCom_DataValid)
    {
        if(ControlMes.Auto_YawAngle != yaw_target_last)
        {
        yaw_target = Yaw_GetPos() + ControlMes.Auto_YawAngle;
        }
        yaw_target_last = ControlMes.Auto_YawAngle;
    }
    //yaw_target = 50000.0f; // 测试用, 让Yaw转到50000刻度2.32cm
    M6020s_Yaw.targetAngle = (int32_t)yaw_target;

    // === 外环(线性位置环): totalAngle 误差 -> 目标速度, 不做角度环绕(支持多圈) ===
    float yawTargetSpeed = PID_Advanced_Calc(&M6020s_YawOPID,
                                             (float)M6020s_Yaw.targetAngle,
                                             Yaw_GetPos());

    // 显式速度限幅(防止位置增益过大导致疯转)
    if (yawTargetSpeed >  AIM_YAW_SPD_LIMIT) yawTargetSpeed =  AIM_YAW_SPD_LIMIT;
    if (yawTargetSpeed < -AIM_YAW_SPD_LIMIT) yawTargetSpeed = -AIM_YAW_SPD_LIMIT;

    M6020s_Yaw.targetSpeed = (int32_t)yawTargetSpeed; // 记录目标速度(调试观察, 控制走浮点值)

    // === 内环(速度环): 速度误差 -> 电流, 速度反馈先过一阶卡尔曼 ===
    float yawFilteredSpeed = One_Kalman_Filter(&Yaw_Speed_Kalman, (float)M6020s_Yaw.realSpeed);
    float yawOutCurrent = PID_Advanced_Calc(&M6020s_YawIPID, yawTargetSpeed, yawFilteredSpeed);

    M6020s_Yaw.outCurrent = (int16_t)yawOutCurrent;

    M6020_Fun.M6020_setVoltage(M6020s_Yaw.outCurrent, 0, 0, 0, CAN2_0x1ff_Tx_Data);
    CAN_SendData(CAN_SendHandle, &hcan2, CAN_ID_STD, M6020_SENDID, CAN2_0x1ff_Tx_Data);
}

void Aiming_Pitch(void)
{
    // 多圈目标角: 首周期锁定当前 totalAngle 避免上电跳变, 之后由遥控器左摇杆增量累加(不再环绕)
    static float pitch_target = 0.0f;
    static uint8_t pitch_target_inited = 0;
    static float pitch_target_last = 0.0f;
    static float pitch_position = 0.0f;
    if (!pitch_target_inited)
    {
        pitch_target = Pitch_GetPos();   // 上电锁定当前位置(相对标零零点)
        pitch_target_inited = 1;
    }

    // 每周期目标角增量, 并限幅到电机最大转速以内
    float pitch_inc = (float)sbus_rx_data.pitch * AIM_PITCH_WHEEL_SCALE;
    if (pitch_inc >  AIM_PITCH_MAX_TARGET_INC) pitch_inc =  AIM_PITCH_MAX_TARGET_INC;
    if (pitch_inc < -AIM_PITCH_MAX_TARGET_INC) pitch_inc = -AIM_PITCH_MAX_TARGET_INC;
    pitch_target += pitch_inc;
    pitch_position = Pitch_GetPos();


    // 上位机有效数据(第一帧CRC通过0xCD)到达前, 保持上电锁定当前位置, 避免跳零
    if (UpperCom_DataValid)
    {
        if(ControlMes.Auto_PitchPosition != pitch_target_last)
        {
        pitch_target = -ControlMes.Auto_PitchPosition;
        }
        pitch_target_last = ControlMes.Auto_PitchPosition;
    }
    //pitch_target = -5000000.0f; // 测试用, 让Pitch转到-5000000刻度6.763cm
    M2006_Array[Pitch_Motor].targetAngle = (int32_t)pitch_target;

    //=== 外环(线性位置环): totalAngle 误差 -> 目标速度, 不做角度环绕(支持多圈) ===
    float pitchTargetSpeed = PID_Advanced_Calc(&M2006s_PitchOPID,
                                               (float)M2006_Array[Pitch_Motor].targetAngle,
                                               Pitch_GetPos());

    // 显式速度限幅(防止位置增益过大导致疯转)
    if (pitchTargetSpeed >  AIM_PITCH_SPD_LIMIT) pitchTargetSpeed =  AIM_PITCH_SPD_LIMIT;
    if (pitchTargetSpeed < -AIM_PITCH_SPD_LIMIT) pitchTargetSpeed = -AIM_PITCH_SPD_LIMIT;

    M2006_Array[Pitch_Motor].targetSpeed = (int16_t)pitchTargetSpeed; // 记录目标速度(调试观察)

    // === 内环(速度环): 速度误差 -> 电流, 速度反馈直通(无滤波) ===
    float pitchOutCurrent = PID_Advanced_Calc(&M2006s_PitchIPID, pitchTargetSpeed, (float)M2006_Array[Pitch_Motor].realSpeed);

    M2006_Array[Pitch_Motor].outCurrent = (int16_t)pitchOutCurrent;

    // 打包电流并发送 (Pitch电机ESC ID=7 -> 0x1FF 控制帧第3槽位 iq3, 已改挂 CAN1)
    M2006_FUN.M2006_setCurrent(0, 0, M2006_Array[Pitch_Motor].outCurrent, 0, CAN1_0x1ff_Tx_Data);
    CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, M2006_SENDID, CAN1_0x1ff_Tx_Data);
}

uint8_t IsAmingDone(void){
    /* Yaw到位判定: |targetAngle - 有效位置| <= 死区 */
    int32_t yaw_err = M6020s_Yaw.targetAngle - (int32_t)Yaw_GetPos();
    if (yaw_err < 0) yaw_err = -yaw_err;
    uint8_t yaw_done = (uint8_t)(yaw_err <= AIM_YAW_REACH_ERR);

    /* Pitch到位判定: |targetAngle - 有效位置| <= 死区 */
    int32_t pitch_err = M2006_Array[Pitch_Motor].targetAngle - (int32_t)Pitch_GetPos();
    if (pitch_err < 0) pitch_err = -pitch_err;
    uint8_t pitch_done = (uint8_t)(pitch_err <= AIM_PITCH_REACH_ERR);

    return (yaw_done && pitch_done);
}