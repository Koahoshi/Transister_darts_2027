#include "Servo.h"



void ServoSetAngle(TIM_HandleTypeDef *htim, uint32_t Channel, uint16_t angle)
{
    uint16_t pulse;

    /* Clamp angle to valid range 0° ~ 270° */
    if (angle > 270) {
        angle = 270;
    }

    /* Linear mapping: pulse = 500 + (angle / 270) * (2500 - 500)
       Computed as: pulse = 500 + (angle * 2000) / 270
       Intermediate cast to uint32_t to avoid overflow */
    pulse = (uint16_t)(500 + ((uint32_t)angle * 2000) / 270);

    /* Set PWM compare value on the specified Timer Channel */
    __HAL_TIM_SET_COMPARE(htim, Channel, pulse);
}
