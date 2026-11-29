/**
 * @file G6220_Motor.h
 * @author ZS (2729511164@qq.com)
 * @brief 达妙 DM-G6220 云台电机驱动 (MIT模式)
 * @version 0.1
 * @date 2025-01-15
 *
 * @copyright Copyright (c)
 *
 * @note  
 */
#ifndef __G6220_MOTOR_H
#define __G6220_MOTOR_H

#include "can.h"
#include "main.h"
#include "typedef.h"
#include "Task_CanReceive.h"
#include "DT7.h"
#include "BSP_Can.h"

/* ================================================================
 *  CAN ID 配置 (达妙上位机可配, 以下为默认值)
 * ================================================================ */

/** @brief 电机 CAN ID (Slave ID, 通过达妙上位机配置, 默认 0x01) */
#define G6220_MOTOR1_ID         0x01

/** @brief 反馈帧 Master ID (上位机配置, 默认 0x00, 建议不与 Slave ID 冲突) */
#define G6220_READID_MASTER     0x00

/** @brief MIT 模式发送 ID = motor_id + 0x000 */
#define G6220_SENDID_MIT        (G6220_MOTOR1_ID + 0x000)

/** @brief 位置-速度模式发送 ID = motor_id + 0x100 */
#define G6220_SENDID_POSVEL     (G6220_MOTOR1_ID + 0x100)

/** @brief 速度模式发送 ID = motor_id + 0x200 */
#define G6220_SENDID_VEL        (G6220_MOTOR1_ID + 0x200)

/* ================================================================
 *  MIT 模式参数范围
 * ================================================================ */

#define G6220_P_MAX     12.5f       /**< 位置最大值 (rad) */
#define G6220_P_MIN     (-12.5f)    /**< 位置最小值 (rad) */
#define G6220_V_MAX     45.0f       /**< 速度最大值 (rad/s), 固件可选 25~45 */
#define G6220_V_MIN     (-45.0f)    /**< 速度最小值 (rad/s) */
#define G6220_KP_MAX    500.0f      /**< 位置比例增益  */
#define G6220_KP_MIN    0.0f
#define G6220_KD_MAX    5.0f        /**< 速度阻尼增益  */
#define G6220_KD_MIN    0.0f
#define G6220_T_MAX     10.0f       /**< 前馈力矩范围 (N·m), MIT 帧里直接用 N·m */
#define G6220_T_MIN     (-10.0f)


/* ================================================================
 *  电机状态码 (反馈帧 data[1] bit[7:4])
 * ================================================================ */
typedef enum
{
    G6220_STATE_DISABLE      = 0x00,  /**< 失能 (上电默认, 红灯) */
    G6220_STATE_ENABLE       = 0x01,  /**< 使能 (绿灯) */
    G6220_STATE_OVERVOLT     = 0x08,  /**< 过压 */
    G6220_STATE_UNDERVOLT    = 0x09,  /**< 欠压 */
    G6220_STATE_OVERCURRENT  = 0x0A,  /**< 过流 */
    G6220_STATE_MOS_OVERHEAT = 0x0B,  /**< MOSFET 过温 */
    G6220_STATE_COIL_OVERHEAT= 0x0C,  /**< 电机线圈过温 */
    G6220_STATE_COMM_LOSS    = 0x0D,  /**< 通信丢失 */
    G6220_STATE_OVERLOAD     = 0x0E,  /**< 过载 */
} G6220_State_e;

/* ================================================================
 *  控制模式 (CAN ID 偏移量)
 * ================================================================ */
typedef enum
{
    G6220_MODE_MIT       = 0x000,  /**< MIT 模式 (并联: 位置环 + 速度环 + 前馈力矩) */
    G6220_MODE_POS_VEL   = 0x100,  /**< 位置-速度模式 (三环串联: 位置→速度→电流) */
    G6220_MODE_VELOCITY  = 0x200,  /**< 速度模式 (仅速度环) */
    G6220_MODE_POS_FORCE = 0x300,  /**< 力位混合模式 */
} G6220_Mode_e;

/* ================================================================
 *  电机数据结构体
 * ================================================================ */
typedef struct
{
    /* ---- 反馈数据 ---- */
    uint8_t  mst_id;            /**< 主控制器 ID (反馈帧 data[0]) */
    uint8_t  state;             /**< 电机状态码 @ref G6220_State_e */
    uint8_t  motor_id;          /**< 电机 CAN ID (反馈帧 data[1] bit[3:0]) */

    float    realAngle;         /**< 实际角度 (rad) */
    float    realSpeed;         /**< 实际速度 (rad/s) */
    float    torqueInit;        /**< 原始力矩值 (uint12) */
    float    torque;            /**< 实际力矩 (映射值, 非 N·m) */
    float    angleInit;         /**< 原始角度值 (uint16) */
    float    speedInit;         /**< 原始速度值 (uint12) */

    uint8_t  temperatureMOS;    /**< MOSFET 温度 (℃) */
    /* 注: G6220 标准反馈帧不含 T_Rotor, 仅含 T_MOS */

    /* ---- 多圈计数 ---- */
    uint16_t lastAngle;         /**< 上一帧原始角度 */
    int16_t  turnCount;         /**< 转动圈数 */
    float    totalAngle;        /**< 累计总角度 (= realAngle + 8192*turnCount) */

    /* ---- 目标值 ---- */
    int32_t  targetSpeed;       /**< 目标速度 */
    int32_t  targetAngle;       /**< 目标角度 */

    /* ---- PID / 控制输出 ---- */
    float    outPosition;       /**< 目标位置 (rad), 写入 MIT 帧 */
    float    outSpeed;          /**< 目标速度 (rad/s), 写入 MIT 帧 */
    float    outTorque;         /**< 前馈力矩, 写入 MIT 帧 */
    float    outKp;             /**< MIT 模式 Kp 输出 */
    float    outKd;             /**< MIT 模式 Kd 输出 */

    /* ---- 通信状态 ---- */
    uint8_t  InfoUpdateFlag;    /**< 数据更新标志 (1=本周期有新数据) */
    uint16_t InfoUpdateFrame;   /**< 帧率统计计数器 */
    uint8_t  OffLineFlag;       /**< 离线标志 (1=电机离线) */
} G6220s_t;

/* ================================================================
 *  电机实例声明
 * ================================================================ */
extern G6220s_t G6220s_Row;


/* ================================================================
 *  电机索引枚举
 * ================================================================ */
typedef enum
{
    G6220_Row = 0,

    G6220_MOTOR_NUM       /**< 电机总数 */
} G6220Name_e;

/* ================================================================
 *  函数声明
 * ================================================================ */
void G6220_setParameter(float pos_des, float vel_des, float kp, float kd, float t_ff, uint8_t *data);
void G6220_Enable(void);
void G6220_Disable(void);
void G6220_Save_Pos_Zero(void);
void G6220_getInfo(Can_Export_Data_t RxMessage);
void G6220_setTargetAngle(G6220s_t *motor, int32_t angle);
void G6220_Reset(G6220s_t *motor);
void Check_G6220(void);
void G6220_Debug(void);

#endif /* __G6220_MOTOR_H */
