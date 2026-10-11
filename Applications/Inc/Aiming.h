#ifndef __AIMING_H
#define __AIMING_H

#include "main.h"
#include "typedef.h"
#include "BSP_Can.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Extern_Handles.h"
#include "M6020_Motor.h"
#include "M2006_Motor.h"
#include "pid.h"

extern uint8_t Aiming_ZeroDone;   /* 1 = 两轴上电标零完成 */

void Aiming_Init(void);
void Aiming_SetZero(void);
void Aiming_Yaw(void);
void Aiming_Pitch(void);
float Yaw_GetPos(void);
float Pitch_GetPos(void);

uint8_t IsAmingDone(void);

#endif