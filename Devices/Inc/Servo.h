#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"


void ServoSetAngle(TIM_HandleTypeDef *htim, uint32_t Channel, uint16_t angle);

#endif