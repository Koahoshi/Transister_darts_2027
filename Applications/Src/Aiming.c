#include "Aiming.h"
#include "DT7.h"

/* ================================================================
 * Yaw轴高级PID实例定义 (在 pid.h 中已 extern 声明)
 * ================================================================ */
pid_advanced_t M6020s_YawOPID;       // Yaw 位置环(外环): 角度 -> 目标速度
pid_advanced_t M6020s_YawIPID;       // Yaw 速度环(内环): 速度 -> 电流
pid_advanced_t M6020s_Yaw_SpeedPID;  // (备用)

/* Yaw 速度反馈一阶卡尔曼滤波器 */
static One_Kalman_t Yaw_Speed_Kalman;

/* ================================================================
 * Yaw 串级双环控制参数
 * ================================================================ */
#define AIM_YAW_TARGET_ECD      0.0f   /* 上电后要转到的指定编码值(0~8191) */
#define AIM_YAW_WHEEL_SCALE     0.05f      /* 拨轮->目标角度每周期增益(越小越慢) */
#define AIM_YAW_MAX_TARGET_INC  80.0f     /* 目标角每周期增量限幅(刻度, ≈300RPM, 防止目标超出电机最大转速) */

/* --- 外环: 位置环 (角度 -> 目标速度) --- */
#define AIM_YAW_POS_KP          0.6f
#define AIM_YAW_POS_KI          0.0f
#define AIM_YAW_POS_KD          1.0f
#define AIM_YAW_POS_KF          0.1f   /* 注: 角度位置式PID当前未启用前馈 */
#define AIM_YAW_POS_MAXOUT      1000.0f   /* 外环输出限幅 = 目标速度上限(RPM) */
#define AIM_YAW_POS_INTLIMIT    300.0f    /* 外环积分限幅(RPM) */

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

void Aiming_Init(void)
{
    M6020_Fun.M6020_Reset(&M6020s_Yaw); // 复位Yaw电机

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
    
}

void Aiming_Yaw(void)
{
    // 目标角度: 上电初值为 AIM_YAW_TARGET_ECD, 之后由 DT7 ch0 增量累加
    static float yaw_target = AIM_YAW_TARGET_ECD;

    // 每周期目标角增量, 并限幅到电机最大转速以内, 防止目标"跑赢"电机后在角度环绕处 P 项反向造成急停
    float yaw_inc = (float)RC_CtrlData.rc.ch1 * AIM_YAW_WHEEL_SCALE;
    if (yaw_inc >  AIM_YAW_MAX_TARGET_INC) yaw_inc =  AIM_YAW_MAX_TARGET_INC;
    if (yaw_inc < -AIM_YAW_MAX_TARGET_INC) yaw_inc = -AIM_YAW_MAX_TARGET_INC;
    yaw_target += yaw_inc;

    // 环绕到 [0, 8192): 编码器全量程 0~8191 共 8192 个刻度
    yaw_target = fmodf(yaw_target, M6020_mAngle + 1.0f);
    if (yaw_target < 0.0f) {
        yaw_target += M6020_mAngle + 1.0f;
    }

    M6020s_Yaw.targetAngle = (int32_t)yaw_target;

    // === 外环(位置环): 角度误差 -> 目标速度 ===
    float yawTargetSpeed = PID_Advanced_Angle_Calc_Positional(&M6020s_YawOPID,
                                                              (float)M6020s_Yaw.targetAngle,
                                                              (float)M6020s_Yaw.realAngle,
                                                              M6020_mAngle);
    M6020s_Yaw.targetSpeed = (int32_t)yawTargetSpeed; // 记录目标速度(调试观察, 控制走浮点值)

    // === 内环(速度环): 速度误差 -> 电流, 速度反馈先过一阶卡尔曼 ===
    float yawFilteredSpeed = One_Kalman_Filter(&Yaw_Speed_Kalman, (float)M6020s_Yaw.realSpeed);
    float yawOutCurrent = PID_Advanced_Calc(&M6020s_YawIPID, yawTargetSpeed, yawFilteredSpeed);

    M6020s_Yaw.outCurrent = (int16_t)yawOutCurrent;

    // 打包电流并发送 (Yaw电机ID=1 -> uq1)
    M6020_Fun.M6020_setVoltage(M6020s_Yaw.outCurrent, 0, 0, 0, CAN1_0x1ff_Tx_Data);
    CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, M6020_SENDID, CAN1_0x1ff_Tx_Data);
}
