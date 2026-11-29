#ifndef __SHOOT_H
#define __SHOOT_H

#include "main.h"
#include "DJI_VT13.h"
#include "Servo.h"
#include "tim.h"
#include "Reload.h"
#include "DT7.h"
#include "Draw.h"
#include "Protocol_UpperComputer.h"

typedef enum
{
    SHOOT_IDLE = 0,
    SHOOT_HOLD,
    SHOOT_DRAW_BACK,
    SHOOT_RELOADING,
} ShootPhase_t;

/* 卸弓 (De_Shoot) 状态机 */
typedef enum
{
    DESHOOT_IDLE = 0, 
    DESHOOT_DRAW,
    DESHOOT_FIRE,
    DESHOOT_BACK,
} DeShootPhase_t;


extern uint8_t Shoot_State;

void Shoot(void);
void De_Shoot(void);
void De_Shoot_Request(void);

#endif // __SHOOT_H
