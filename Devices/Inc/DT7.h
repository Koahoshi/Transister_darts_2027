/**
 * @file DT7.h
 * @author lxr(784457420@qq.com)
 * @brief 
 * @version 1.0
 * @date 2023-9-4
 * 
 * @copyright Copyright (c) 2023
 * 
 */
#ifndef __DT7_H
#define __DT7_H
 
#include "main.h"
#include "usart.h"


/* ----------------------- RC Channel Definition---------------------------- */
#define RC_CH_VALUE_MIN ((uint16_t)364 )
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX ((uint16_t)1684)
/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP ((uint16_t)1)
#define RC_SW_MID ((uint16_t)3)
#define RC_SW_DOWN ((uint16_t)2)

#define RC_FRAME_LENGTH 18u

/* ----------------------- Data Struct ------------------------------------- */
/**
  * @brief  remote control information
  */
typedef  struct
{
	struct
	{
		int16_t ch0;
		int16_t ch1;
		int16_t ch2;
		int16_t ch3;
		uint8_t s1;
		uint8_t s2;
	}rc;

	int16_t wheel;
	
}RC_Ctl_t;

extern RC_Ctl_t RC_CtrlData;
extern uint8_t DT7_RX_Finish;
extern uint8_t DT7_Rx_Data[RC_FRAME_LENGTH];

void DT7_Init(void);
void DT7_Handle(void);
#endif
