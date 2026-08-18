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
#include "pid.h"

void Aiming_Init(void);
void Aiming_Yaw(void);

#endif