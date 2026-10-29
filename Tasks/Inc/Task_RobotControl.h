/**
 * @file Task_RobotControl.h
 * @author MOON
 * @brief
 * @version 0.1
 * @date 2023-08-30 
 *
 * @copyright Copyright (c) 2021
 *
 */ 


#include "BSP_Can.h"
#include "G6220_Motor.h"
#include "Reload.h"
#include "Shoot.h"
#include "Aiming.h"
#include "Draw.h"
#include "Servo.h"
#include "tim.h"
#include "BSP_Delay.h"
#include "DJI_VT13.h"
#include "Draw.h"
#include "M3508_Motor.h"
#include "Collision.h"
#include "SBUS.h"   /* 遥控器: 天地飞 ET07 (SBUS), 取代原 DT7 */

void Robot_Control(void const *argument);

