#include "Servo.h"



void ServoSetAngle(TIM_HandleTypeDef *htim, uint32_t Channel, uint16_t angle)
{
    uint16_t pulse;

    if (angle > 180) {
        angle = 180;
    }

    pulse = (uint16_t)(500 + ((uint32_t)angle * 2000) / 180);

    __HAL_TIM_SET_COMPARE(htim, Channel, pulse);
}
