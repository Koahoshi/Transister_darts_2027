#ifndef __DRAW_H
#define __DRAW_H

#include <stdint.h>
#include "M3508_Motor.h"

void Draw(void);
void Draw_SetZero(void);
void Draw_Init(void);
void Draw_RequestOnce(void); 
uint8_t Draw_Reached(M3508s_t *motor);
int16_t Draw_CascadeCtrl(M3508s_t *motor, uint8_t index);

typedef enum
{
    DRAW_IDLE = 0,
    DRAW_BACK,      /* 拉弓 (drawback) */
    DRAW_RESET,     /* 复位 (与换弹并行) */
} DrawPhase_t;

extern DrawPhase_t draw_phase;  /* 当前 draw 阶段 */
extern uint8_t      Draw_Done;  /* 1 = draw 复位完成 */
extern uint8_t      Draw_ZeroDone; /* 1 = 上电标零完成 */

#endif // __DRAW_H
