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
static uint32_t ReloadServoChannel(uint16_t order);

typedef enum
{
    RELOAD_IDLE = 0,
    RELOAD_WAIT,      /* 舵机推出后等待 */
} ReloadPhase_t;

static ReloadPhase_t reload_phase = RELOAD_IDLE;
static uint32_t      reload_tick  = 0;


#endif // __RELOAD_H
