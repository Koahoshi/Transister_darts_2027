/**
 * @file Protocol_UpperComputer.c
 * @author Why
 * @brief 跟上位机通信的协议
 * @frame 帧头 0x42 0x52  —— ASCII是BR
 *  	  对于弹道数据，第三个字节是命令码,0xCD；
 *  	  第四个字节是数据帧的长度；
 *  	  之后是数据帧，弹道有关的有一个字节
 *		  下位机发给上位机是射速，上位机发给下位机是云台100倍的俯仰*弧度*；
 *	  	  帧尾 一字节的CRC8
 * @version 0.2
 * @date 2024-1-28
 *
 */
#include "Protocol_UpperComputer.h"

#define Pi               3.1416f
#define Angle_To_Rad     (2 * Pi / 360)
#define Darts_Len        1000.0f
#define Len_To_Position  819.2f

/* ================================================================
 * 全局变量定义
 * ================================================================ */
ControlMessge ControlMes;   /* 上位机控制消息实例 */
bool Fire_Flag = false;      /* 开火标志 */
bool UpperCom_DataValid = false;  /* 上位机有效数据标志: 收到第一帧CRC通过0xCD后置true */


/**
 * @brief Yaw 角度(°) -> 编码器位置, 上位机下发角度换算成编码器值
 * @param  Angle 上位机下发的 Yaw 角度(度)
 * @retval 
 */
float Yaw_Angle_To_Position(float Angle)
{
    return tan(Angle * Angle_To_Rad) * Darts_Len * Len_To_Position;
}


/**
 * @brief 十六进制转float
 */
static float R2float(uint8_t *p)
{
	float r;
	memcpy(&r, p, 4);
	return r;
}

/**
 * @brief 十六进制转int16_t
 */
static float R2int16(uint8_t *p)
{
	int16_t r;
	memcpy(&r, p, 2);
	return r;
}

/**
 * @brief  UpperCom下位机与上位机通信，接受上位机的信息。使用USB
 * @param  *Rec 接收到的一帧数据
 * @retval void
 */

void UpperCom_Receive_From_Up(uint8_t Rec[])
{
	/* 先检验帧头 */
	if (Rec[0] != 0x42 || Rec[1] != 0x52)
		return;
	/* 再根据命令码CRC校验 */
	switch (Rec[2])
	{
	case 0xFF:
	case 0x00:
		ControlMes.Auto_YawAngle = M6020s_Yaw.totalAngle;
		ControlMes.Auto_PitchPosition = M2006_Array[Dial_Motor].totalAngle;
		break;
	case 0xCD:
		if (!Verify_CRC8_Check_Sum(Rec, 5 + Rec[3]))
			return;
		UpperCom_DataValid = true;   /* 收到第一帧有效0xCD后解锁瞄准目标 */
		ControlMes.Auto_YawAngle = Yaw_Angle_To_Position(R2float(&Rec[4]));
		ControlMes.Auto_PitchPosition = R2int16(&Rec[8]);
		Fire_Flag = (Rec[10] == 0x01);
		break;
	default:
		return;
	}
}
