#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"
#include "tim.h"

void ServoSetAngle(TIM_HandleTypeDef *htim, uint32_t Channel, uint16_t angle);

#endif // __SERVO_H
