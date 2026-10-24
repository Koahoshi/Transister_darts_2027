/**
 * @file Protocol_UpperComputer.c
 * @author Why
 * @brief 跟上位机(视觉)通信的协议
 * @frame 帧头 0x42 0x52 —— ASCII是BR
 *  	  字段布局与 Protocol/DartMcuProtocol.hpp 保持同步，命令帧共 25 字节：
 *  	  0       帧头第 1 字节，固定 0x42
 *  	  1       帧头第 2 字节，固定 0x52
 *  	  2       协议版本，固定 0x03
 *  	  3       有效载荷长度，固定 20(0x14)
 *  	  4..7    开火许可 int32_t：0 禁止，1 允许
 *  	  8..15   yaw 角度偏差 double：单位 rad，左正右负
 *  	  16..23  目标伸缩量 double：单位 mm，相对标定零点的绝对目标，拉紧为正
 *  	  24      CRC8：校验偏移 0..23 的全部 24 字节
 *  	  所有多字节字段小端序；浮点字段采用 IEEE 754 binary64。
 *  	  下位机回传给上位机的状态帧共 9 字节：
 *  	  0..1    帧头：0x42 0x52
 *  	  2       协议版本：0x03
 *  	  3       有效载荷长度：4(0x04)
 *  	  4..7    is_stationary：0 移动中，1 静止，小端序
 *  	  8       CRC8：校验偏移 0..7 的全部 8 字节
 * @version 0.3
 * @date 2026-10-03
 *
 */
#include "Protocol_UpperComputer.h"
#include "Aiming.h"

#include <math.h>

/* hUsbDeviceFS 定义在 usb_device.c, 头文件未声明, 此处按发送前的状态检查需要引入 */
extern USBD_HandleTypeDef hUsbDeviceFS;

#define Darts_Len        482.5f
#define Yaw_Len_To_Position  2048.0f
#define Pitch_Len_To_Position  73728.0f
#define Zero_To_Center_mm    4.0f

/* 帧字段偏移与长度(与 DartMcuProtocol.hpp 对齐) */
/* UpperCom_Version / UpperCom_Payload_Size 在 Protocol_UpperComputer.h 里定义 */
#define UpperCom_CRC_Size      24u   /* 参与 CRC8 的字节数：偏移 0..23 */
#define UpperCom_Off_Fire      4u    /* 开火许可 int32_t 起始偏移 */
#define UpperCom_Off_Yaw       8u    /* yaw 角度偏差 double 起始偏移 */
#define UpperCom_Off_Stretch   16u   /* 目标伸缩量 double 起始偏移 */

_Static_assert(UpperCom_MAX_BUF == UpperCom_CRC_Size + 1,
               "UpperCom_MAX_BUF 必须等于 25 字节命令帧长度");

/* 回传状态帧字段偏移与长度(与 DartMcuProtocol.hpp 的 kReceiveFrameSize 对齐) */
#define UpperCom_Status_Version      0x03u
#define UpperCom_Status_Payload_Size 4u   /* 载荷仅一个 int32_t */
#define UpperCom_Status_Frame_Size   9u
#define UpperCom_Off_Stationary      4u   /* is_stationary int32_t 起始偏移 */

/* 发送缓冲: CDC_Transmit_FS 只挂载指针, 实际发送在 USB 中断里完成,
 * 因此缓冲必须在传输结束前一直有效, 不能用局部数组。 */
static uint8_t UpperCom_TxFrame[UpperCom_Status_Frame_Size];

/* ================================================================
 * 全局变量定义
 * ================================================================ */
ControlMessge ControlMes;   /* 上位机控制消息实例 */
bool UpperCom_DataValid = false;  /* 上位机有效数据标志: 收到第一帧CRC通过的命令帧后置true */


/**
 * @brief Yaw 角度偏差(rad) -> 编码器位置, 上位机下发弧度偏差换算成编码器值
 * @param  Rad 上位机下发的 yaw 角度偏差(rad, 左正右负)
 * @retval 编码器目标位置(计数)
 */
float Yaw_Position_To_Rad(float Position)
{
    return atanf((Position / Yaw_Len_To_Position + Zero_To_Center_mm) / Darts_Len);
}
float Yaw_Rad_To_Position(float Rad)
{
    return (tanf(Rad + Yaw_Position_To_Rad(Yaw_GetPos())))  * Darts_Len * Yaw_Len_To_Position - Yaw_GetPos() - Zero_To_Center_mm * Yaw_Len_To_Position;
}
float Pitch_mm_To_Position(float mm)
{
    return mm * Pitch_Len_To_Position;
}

/**
 * @brief 小端序读取无符号整数, 低字节在前(协议所有多字节字段均为小端序)
 * @param  p 首字节地址; size 参与字节数
 */
static uint32_t UpperCom_ReadLE(const uint8_t *p, uint8_t size)
{
    uint32_t value = 0;
    uint8_t i;

    for (i = 0; i < size; i++)
        value |= (uint32_t)p[i] << (8 * i);
    return value;
}


/**
 * @brief 小端序写入整数, 低字节在前(与上位机解包约定一致)
 * @param  p 首字节地址; value 待写入值; size 写入字节数
 */
static void UpperCom_WriteLE(uint8_t *p, uint32_t value, uint8_t size)
{
    uint8_t i;

    for (i = 0; i < size; i++)
        p[i] = (uint8_t)(value >> (8 * i));
}


/**
 * @brief 小端序 8 字节 -> double
 *        逐字节装配位模式, 避免在未对齐地址上直接访问 double
 */
static double UpperCom_ReadDouble(const uint8_t *p)
{
    uint64_t bits = 0;
    double value;
    uint8_t i;

    for (i = 0; i < 8; i++)
        bits |= (uint64_t)p[i] << (8 * i);
    memcpy(&value, &bits, sizeof(value));
    return value;
}


/**
 * @brief  UpperCom下位机与上位机通信，接受上位机的信息。使用USB
 * @param  *Rec 接收到的一帧数据(25 字节)
 * @retval void
 * @note   先整帧解算到局部变量, 全部字段合法后再统一提交全局状态,
 *         避免非法帧把 ControlMes 改成半新半旧的值。
 */
void UpperCom_Receive_From_Up(uint8_t Rec[])
{
    uint32_t permission;
    double yaw_rad;
    double stretch_mm;

    /* 先检验帧头 */
    if (Rec[0] != 0x42 || Rec[1] != 0x52)
        return;
    /* 再检验协议版本与有效载荷长度 */
    if (Rec[2] != UpperCom_Version || Rec[3] != UpperCom_Payload_Size)
        return;
    /* CRC8: 校验偏移 0..23 共 24 字节, 与帧尾第 25 字节比较 */
    if (!Verify_CRC8_Check_Sum(Rec, UpperCom_CRC_Size + 1))
        return;

    /* 开火许可: 只接受 0/1, 其余取值(含负数编码)一律丢弃 */
    permission = UpperCom_ReadLE(&Rec[UpperCom_Off_Fire], 4);
    if (permission > 1u)
        return;

    /* yaw 偏差与目标伸缩量均为 double, 拒绝 NaN 与正负无穷 */
    yaw_rad = UpperCom_ReadDouble(&Rec[UpperCom_Off_Yaw]);
    stretch_mm = UpperCom_ReadDouble(&Rec[UpperCom_Off_Stretch]);
    if (!isfinite(yaw_rad) || !isfinite(stretch_mm))
        return;

    /* 角度/长度 -> 编码器目标位置, 全部合法后再提交 */
    ControlMes.Auto_YawAngle = Yaw_Rad_To_Position((float)yaw_rad);
    ControlMes.Auto_PitchPosition = Pitch_mm_To_Position((float)stretch_mm);
    ControlMes.shoot_state = (uint8_t)permission;
    UpperCom_DataValid = true;   /* 收到第一帧有效命令后解锁瞄准目标 */
}


/**
 * @brief 发送缓冲是否可写
 * @retval true 表示 USB 已枚举完成且上一次发送已结束
 * @note   USB 未枚举完成时 pClassData 为空, 直接发送会解引用空指针;
 *         上一次发送未结束时覆盖缓冲会改到正在传输中的内容, 两种情况都要挡掉。
 */
static bool UpperCom_TxReady(void)
{
    const USBD_CDC_HandleTypeDef *hcdc =
        (const USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
           hcdc != NULL && hcdc->TxState == 0;
}


/**
 * @brief  UpperCom下位机向上位机回传状态，使用USB
 * @param  void
 * @retval void
 * @note   回传 9 字节状态帧, is_stationary 由 IsAmingDone() 得到:
 *         0 表示移动中, 1 表示静止, 小端序 int32_t。
 *         上位机需在 decode 返回 true 且该字段为 1 时才允许后续步骤,
 *         并由上位机侧记录接收时间做通信超时判定。
 *         调用者按固定周期调用即可, 上一次未发完时本帧直接丢弃, 不阻塞。
 */
void UpperCom_To_Up(void)
{
    if (!UpperCom_TxReady())
        return;

    /* 帧头 0x42 0x52 + 版本 + 载荷长度 */
    UpperCom_TxFrame[0] = 0x42;
    UpperCom_TxFrame[1] = 0x52;
    UpperCom_TxFrame[2] = UpperCom_Status_Version;
    UpperCom_TxFrame[3] = UpperCom_Status_Payload_Size;

    /* 到位判定结果: 1 静止, 0 移动中 */
    UpperCom_WriteLE(&UpperCom_TxFrame[UpperCom_Off_Stationary],
                     (uint32_t)(IsAmingDone()),
                     UpperCom_Status_Payload_Size);

    /* CRC8 覆盖偏移 0..7 共 8 字节, 写入第 9 字节 */
    Append_CRC8_Check_Sum(UpperCom_TxFrame, UpperCom_Status_Frame_Size);

    CDC_Transmit_FS(UpperCom_TxFrame, UpperCom_Status_Frame_Size);
}
