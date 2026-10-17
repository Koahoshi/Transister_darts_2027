/**
 * @file Protocol_UpperComputer.c
 * @author Why
 * @brief 跟上位机通信的协议
 * @version 0.1
 * @date 2023-10-02
 *
 */

#ifndef PROTOCOL_UPPERCOMPUTER_H
#define PROTOCOL_UPPERCOMPUTER_H

#include "CRC.h"
#include "usart.h"
#include "PID.h"
#include "usbd_cdc_if.h"
#include "M2006_Motor.h"
#include "M6020_Motor.h"
#include "Aiming.h"

void UpperCom_Receive_From_Up(uint8_t Rec[]);
void UpperCom_To_Up(void);   // 按周期回传 9 字节状态帧(is_stationary = IsAmingDone())
float Yaw_Rad_To_Position(float Rad);
float Pitch_mm_To_Position(float mm);

// 命令帧常量, 与 DartMcuProtocol.hpp 的 kFrameSize/kVersion/kPayloadSize 一致
// (USB 接收层做分包重组时也要用, 所以放在头文件)
#define UpperCom_MAX_BUF       25    // 命令帧总长
#define UpperCom_Version       0x03u // 帧内偏移 2: 协议版本
#define UpperCom_Payload_Size  20u   // 帧内偏移 3: 有效载荷长度



// 定义CAN报文的结构体
typedef struct
{
    float Auto_YawAngle;        // yaw 编码器目标位置(计数), 由下发弧度偏差换算
    float Auto_PitchPosition;   // 伸缩编码器目标位置(计数), 由下发毫米值换算
	uint8_t shoot_state;        // 开火许可: 0 禁止, 1 允许
	uint8_t modelFlag;	   // 比赛、检录模式
	uint8_t reset_Flag;	   // 复位标志
	uint8_t Check_In_Flag; // 检录开关
	uint8_t tnndcolor;	   // 己方颜色，1为红，2为蓝
	uint16_t game_start;    // 比赛开始标志（未开始为1，准备、自检、比赛中为1）

} ControlMessge;

extern ControlMessge ControlMes;



extern bool Fire_Flag;
extern bool UpperCom_DataValid;
#endif
