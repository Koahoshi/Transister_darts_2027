/**
 * @file G6220_Motor.c
 * @author ZS (2729511164@qq.com)
 * @brief 达妙 DM-G6220 云台电机驱动实现
 * @version 0.1
 * @date 2025-01-15
 *
 * @copyright Copyright (c)
 *
 * @note  
 */
#include "G6220_Motor.h"



G6220s_t G6220s_Row;
G6220s_t *G6220_Array[G6220_MOTOR_NUM] = {&G6220s_Row};

/* ================================================================
 *  工具函数: uint <-> float 线性映射 
 * ================================================================ */

/**
 * @brief  uint 类型转换为 float 类型
 * @param  X_int  无符号整数值
 * @param  X_min  物理量最小值
 * @param  X_max  物理量最大值
 * @param  Bits   位宽
 * @retval 浮点物理值
 */
static float uint_to_float(int X_int, float X_min, float X_max, int Bits)
{
    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int) * span / ((float)((1 << Bits) - 1)) + offset;
}

/**
 * @brief  float 类型转换为 uint 类型
 * @param  X_float  浮点物理值
 * @param  X_min    物理量最小值
 * @param  X_max    物理量最大值
 * @param  bits     位宽
 * @retval 无符号整数值
 */
static int float_to_uint(float X_float, float X_min, float X_max, int bits)
{
    float span = X_max - X_min;
    float offset = X_min;
    return (int)((X_float - offset) * ((float)((1 << bits) - 1)) / span);
}

/* ================================================================
 *  MIT 模式控制
 * ================================================================ */

/**
 * @brief  设置 G6220 MIT 模式控制参数
 * @param  pos_des  目标位置 (rad), 范围 ±12.5
 * @param  vel_des  目标速度 (rad/s), 范围 ±45
 * @param  kp       位置比例增益, 范围 0~500
 * @param  kd       速度阻尼增益, 范围 0~5
 * @param  t_ff     前馈力矩 (映射值), 范围 ±200
 * @param  data     输出的 8 字节 CAN 数据缓冲区
 * @retval None
 *
 * @note   
 */
void G6220_setParameter(float pos_des, float vel_des, float kp, float kd, float t_ff, uint8_t *data)
{

    uint16_t Pos_Tmp, Vel_Tmp, Torque_Tmp, KP_Tmp, KD_Tmp;


    Pos_Tmp    = float_to_uint(pos_des, G6220_P_MIN, G6220_P_MAX, 16);
    Vel_Tmp    = float_to_uint(vel_des, G6220_V_MIN, G6220_V_MAX, 12);
    Torque_Tmp = float_to_uint(t_ff,    G6220_T_MIN, G6220_T_MAX, 12);
    KP_Tmp     = float_to_uint(kp,      G6220_KP_MIN, G6220_KP_MAX, 12);
    KD_Tmp     = float_to_uint(kd,      G6220_KD_MIN, G6220_KD_MAX, 12);


    data[0] = (uint8_t)(Pos_Tmp >> 8);                                          /* Pos[15:8] */
    data[1] = (uint8_t)(Pos_Tmp);                                               /* Pos[7:0]  */
    data[2] = (uint8_t)(Vel_Tmp >> 4);                                          /* Vel[11:4] */
    data[3] = (uint8_t)((Vel_Tmp & 0x0F) << 4) | (uint8_t)(KP_Tmp >> 8);       /* [Vel[3:0] | Kp[11:8]] */
    data[4] = (uint8_t)(KP_Tmp);                                                /* Kp[7:0]   */
    data[5] = (uint8_t)(KD_Tmp >> 4);                                           /* Kd[11:4]  */
    data[6] = (uint8_t)((KD_Tmp & 0x0F) << 4) | (uint8_t)(Torque_Tmp >> 8);    /* [Kd[3:0] | Torque[11:8]] */
    data[7] = (uint8_t)(Torque_Tmp);                                            /* Torque[7:0] */
}

/* ================================================================
 *  电机使能 / 失能 / 零点保存
 * ================================================================ */

/**
 * @brief  使能 G6220 电机
 * @note   发送使能命令至 MIT 模式 CAN ID。
 *         使能成功后电机指示灯由红变绿。
 *         data[7]=0xFC 为使能魔术字
 */
void G6220_Enable(void)
{
    Can_Send_Data_t Can_Send_Data;

    Can_Send_Data.CAN_TxHeader.StdId = G6220_SENDID_MIT;
    Can_Send_Data.CAN_TxHeader.IDE = CAN_ID_STD;
    Can_Send_Data.CAN_TxHeader.RTR = CAN_RTR_DATA;
    Can_Send_Data.CAN_TxHeader.DLC = 0x08;
    Can_Send_Data.CAN_TxHeader.TransmitGlobalTime = DISABLE;

    Can_Send_Data.CANx_Send_RxMessage[0] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[1] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[2] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[3] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[4] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[5] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[6] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[7] = 0xFC;   /* 使能魔术字 */
    
    CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, G6220_SENDID_MIT, Can_Send_Data.CANx_Send_RxMessage);
}


/**
 * @brief  保存 G6220 电机当前位置为零点
 * @note   data[7]=0xFE 为保存零点魔术字。
 */
void G6220_Save_Pos_Zero(void)
{
    Can_Send_Data_t Can_Send_Data;

    Can_Send_Data.CAN_TxHeader.StdId = G6220_SENDID_MIT;
    Can_Send_Data.CAN_TxHeader.IDE = CAN_ID_STD;
    Can_Send_Data.CAN_TxHeader.RTR = CAN_RTR_DATA;
    Can_Send_Data.CAN_TxHeader.DLC = 0x08;
    Can_Send_Data.CAN_TxHeader.TransmitGlobalTime = DISABLE;

    Can_Send_Data.CANx_Send_RxMessage[0] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[1] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[2] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[3] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[4] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[5] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[6] = 0xFF;
    Can_Send_Data.CANx_Send_RxMessage[7] = 0xFE;   /* 保存零点魔术字 */

    CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, G6220_SENDID_MIT, Can_Send_Data.CANx_Send_RxMessage);
}


/**
 * @brief  从 CAN 反馈帧解析 G6220 电机信息
 * @param  RxMessage  FDCAN 报文接收结构体
 * @retval None
 *
 * @note   
 */
void G6220_getInfo(Can_Export_Data_t RxMessage)
{
    /* ---- 从 data[1] 提取电机 ID 和状态  ---- */
    uint8_t motor_id = RxMessage.CANx_Export_RxMessage[1] & 0x0F;   /* data[1] bit[3:0] */
    uint8_t state    = RxMessage.CANx_Export_RxMessage[1] >> 4;      /* data[1] bit[7:4] */
    uint8_t mst_id   = RxMessage.CANx_Export_RxMessage[0];           /* data[0] = MST_ID */

    /* 根据电机 ID 确定数组索引 */
    int32_t index = (int32_t)motor_id - G6220_MOTOR1_ID;
    if (index < 0 || index >= G6220_MOTOR_NUM)
    {
        return;  /* ID 不匹配, 忽略此帧 */
    }

    /* ---- 保存上一帧角度用于多圈计算 ---- */
    G6220_Array[index]->lastAngle = G6220_Array[index]->realAngle;

    /* ---- 更新状态字段 ---- */
    G6220_Array[index]->mst_id   = mst_id;
    G6220_Array[index]->state    = state;
    G6220_Array[index]->motor_id = motor_id;

    /* ---- 解析 16 位位置: data[2:3]  ---- */
    G6220_Array[index]->angleInit = (uint16_t)(
        (RxMessage.CANx_Export_RxMessage[2] << 8) |
         RxMessage.CANx_Export_RxMessage[3]);

    /* ---- 解析 12 位速度: data[4] + data[5]低4位 ---- */

    G6220_Array[index]->speedInit = (uint16_t)(
        (RxMessage.CANx_Export_RxMessage[4] << 4) |
        (RxMessage.CANx_Export_RxMessage[5] & 0x0F));

    /* ---- 解析 12 位力矩: data[5]高4位 + data[6] ---- */
    G6220_Array[index]->torqueInit = (uint16_t)(
        ((RxMessage.CANx_Export_RxMessage[5] & 0xF0) << 4) |
         RxMessage.CANx_Export_RxMessage[6]);

    /* ---- 解析温度: data[7] = T_MOS ---- */

    G6220_Array[index]->temperatureMOS = RxMessage.CANx_Export_RxMessage[7];

    /* ---- 映射到物理值 (使用 G6220 参数范围) ---- */
    G6220_Array[index]->realAngle = uint_to_float(
        G6220_Array[index]->angleInit, G6220_P_MIN, G6220_P_MAX, 16);

    G6220_Array[index]->realSpeed = uint_to_float(
        G6220_Array[index]->speedInit, G6220_V_MIN, G6220_V_MAX, 12);

    G6220_Array[index]->torque = uint_to_float(
        G6220_Array[index]->torqueInit, G6220_T_MIN, G6220_T_MAX, 12);

    /* ---- 多圈计数 ---- */
    if (G6220_Array[index]->realAngle - G6220_Array[index]->lastAngle < -6500)
    {
        G6220_Array[index]->turnCount++;
    }
    if (G6220_Array[index]->lastAngle - G6220_Array[index]->realAngle < -6500)
    {
        G6220_Array[index]->turnCount--;
    }

    G6220_Array[index]->totalAngle =
        G6220_Array[index]->realAngle + (8192 * G6220_Array[index]->turnCount);

    /* ---- 帧率统计, 数据更新标志位 ---- */
    G6220_Array[index]->InfoUpdateFrame++;
    G6220_Array[index]->InfoUpdateFlag = 1;
}

/* ================================================================
 *  目标设定与重置
 * ================================================================ */

/**
 * @brief  设定 G6220 电机的目标角度
 * @param  motor  电机实例指针
 * @param  angle  目标角度值 (编码器单位)
 * @retval None
 */
void G6220_setTargetAngle(G6220s_t *motor, int32_t angle)
{
    motor->targetAngle = angle;
}

/**
 * @brief  重置 G6220 电机多圈累计
 * @note   调用此函数以解决 totalAngle 等溢出问题
 * @param  motor  电机实例指针
 * @retval None
 */
void G6220_Reset(G6220s_t *motor)
{
    motor->lastAngle  = motor->realAngle;
    motor->totalAngle = motor->realAngle;
    motor->turnCount  = 0;
}

/* ================================================================
 *  在线检测
 * ================================================================ */

/**
 * @brief  检测 G6220 电机在线状态
 * @note   若 InfoUpdateFrame 小于阈值则标记离线
 *         应在控制循环中周期性调用 (如 1ms/2ms 周期)
 */
void Check_G6220(void)
{
    for (int i = 0; i < G6220_MOTOR_NUM; i++)
    {
        if (G6220_Array[i]->InfoUpdateFrame < 1)
        {
            G6220_Array[i]->OffLineFlag = 1;
        }
        else
        {
            G6220_Array[i]->OffLineFlag = 0;
        }
        G6220_Array[i]->InfoUpdateFrame = 0;
    }
}

/* ================================================================
 *  调试: 摇杆点动 + 保存零点
 * ================================================================ */

/**
 * @brief 调试模式 ch0 增量系数
 * @note  ch0 满偏 1024, 控制周期 2ms (500Hz)。
 *        满杆速度 = 1024 * 系数 * 500 (rad/s)。
 *        0.00002f -> 满杆约 10.2 rad/s, 小幅度推杆约 1 rad/s, 便于微调。
 *        手感不对就改这个值。
 */
#define G6220_DEBUG_CH0_RATIO   0.000005f

/**
 * @brief  G6220 调试函数 (摇杆点动 + 拨杆保存零点)
 *
 * @note   需周期调用 (与 G6220_setParameter 同一循环, 建议 2ms)。
 *         - ch0 推杆: outPosition 增量累加, 松手停住 (点动)。
 *           增量式, 保存零点后从 0 重新累计, 不会跳。
 *         - s2 上拨 (上升沿): 把当前位置保存为零点, 累计目标同步清零。
 *
 *         注意: 增量累加久了 outPosition 会超出 MIT 量程 ±12.5 rad,
 *         而 float_to_uint 不做限幅, 超范围会在 uint16 里回绕成反向大角度,
 *         导致电机猛冲。因此这里必须夹紧在 G6220_P_MAX / G6220_P_MIN 内。
 */
void G6220_Debug(void)
{
    static uint8_t s2_last = RC_SW_UP;

    /* s2 上拨 (上升沿): 保存当前为零点, 累计目标同步清零 */
    if (RC_CtrlData.rc.s2 == RC_SW_UP && s2_last != RC_SW_UP)
    {
        G6220_Save_Pos_Zero();
        G6220s_Row.outPosition = 0.0f;
    }
    s2_last = RC_CtrlData.rc.s2;

    /* ch0 推杆点动: 增量累加目标位置 (ch0 在 DT7 里已做过 ±10 死区) */
    G6220s_Row.outPosition += (float)RC_CtrlData.rc.ch0 * G6220_DEBUG_CH0_RATIO;

    /* 夹紧在 MIT 位置量程内 (超范围会被 float_to_uint 回绕, 见上面说明) */
    if (G6220s_Row.outPosition > G6220_P_MAX) G6220s_Row.outPosition = G6220_P_MAX;
    if (G6220s_Row.outPosition < G6220_P_MIN) G6220s_Row.outPosition = G6220_P_MIN;
}
