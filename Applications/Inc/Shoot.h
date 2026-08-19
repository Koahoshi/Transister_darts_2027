#ifndef __SHOOT_H
#define __SHOOT_H

#include "main.h"
#include "DJI_VT13.h"
#include "Servo.h"
#include "tim.h"
#include "Reload.h"

typedef enum
{
    SHOOT_IDLE = 0,   /* 等待扳机 */
    SHOOT_HOLD,       /* 发射后保持 */
    SHOOT_RELOADING,  /* 换弹中 */
} ShootPhase_t;

static ShootPhase_t shoot_phase = SHOOT_IDLE;
static uint32_t     shoot_tick  = 0;


extern uint8_t Shoot_State;   /* 1=就绪可发射, 0=换弹中 */

void Shoot(void);

#endif // __SHOOT_H
