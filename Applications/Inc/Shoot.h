#ifndef __SHOOT_H
#define __SHOOT_H

#include "main.h"
#include "DJI_VT13.h"
#include "Servo.h"
#include "tim.h"
#include "Reload.h"
#include "SBUS.h"   /* 遥控器: 天地飞 ET07 (SBUS), 取代 DT7 */
#include "Draw.h"
#include "Protocol_UpperComputer.h"

typedef enum
{
    SHOOT_IDLE = 0,   /* 等待扳机 */
    SHOOT_HOLD,       /* 发射后保持 */
    SHOOT_DRAW_BACK,  /* 拉弓 (drawback) */
    SHOOT_RELOADING,  /* 换弹 + 复位并行 */
} ShootPhase_t;


extern uint8_t Shoot_State;   /* 1=就绪可发射, 0=换弹中 */

void Shoot(void);
void De_Shoot(void);
void De_Shoot_Request(void);   /* 请求卸一次弓 (边沿式, 只跑一轮) */

#endif // __SHOOT_H
