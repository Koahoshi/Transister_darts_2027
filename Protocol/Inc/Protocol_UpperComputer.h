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

void UpperCom_Receive_From_Up(uint8_t Rec[]);
void UpperCom_Send_To_Up(uint8_t COM);
float Yaw_Angle_To_Position(float Angle);


#define UpperCom_MAX_BUF 25
#define Test_Pitch_SEN 22.75556
#define Test_Yaw_SEN 22.75556 // 8192/360 = 22.75556

// 定义CAN报文的结构体
typedef struct
{
    float Auto_YawAngle;
    float Auto_PitchPosition;
	uint8_t shoot_state;
	uint8_t modelFlag;	   // 比赛、检录模式
	uint8_t reset_Flag;	   // 复位标志
	uint8_t Check_In_Flag; // 检录开关
	uint8_t tnndcolor;	   // 己方颜色，1为红，2为蓝
	uint16_t game_start;    // 比赛开始标志（未开始为1，准备、自检、比赛中为1）

} ControlMessge;

extern ControlMessge ControlMes;



extern bool Fire_Flag;
#endif
