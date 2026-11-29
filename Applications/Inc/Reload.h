#ifndef __RELOAD_H
#define __RELOAD_H

#include "main.h"
#include "typedef.h"
#include "BSP_Can.h"
#include "BSP_Delay.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Extern_Handles.h"
#include "G6220_Motor.h"
#include "Servo.h"


void Gimbal_Init(void);
void Reload(void);
void G6220_Set_Rate(void);
void G6220_BootZero(void);
void Reload_Rotate_Step(void);
void Reload_Rotate_Back_Step(void);
void G6220_To_Zero(void);
void G6220_TorqueCalc(void);
void G6220_Debug(void);
uint8_t Reload_Reached(void);
uint32_t ReloadServoChannel(uint16_t order);
uint32_t ReloadServoAngle(uint16_t order);
uint32_t ReloadEleGPIO(uint16_t order);

extern uint8_t Reload_Done;
extern uint8_t Left_num;

extern volatile uint8_t reload_debug;


typedef enum
{
    RELOAD_IDLE = 0,
    RELOAD_MOVE, 
    RELOAD_SERVO_MOVE,
    RELOAD_ELE,
    RELOAD_SERVO_DONE,     
    RELOAD_WAIT,
    RELOAD_TO_ZERO,
} ReloadPhase_t;

#define SHOOT_SERVO_FIRE_ANGLE  50


#endif // __RELOAD_H
