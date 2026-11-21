#ifndef __DRAW_H
#define __DRAW_H

#include <stdint.h>
#include "M3508_Motor.h"

/* 拉弓目标角 (相对标零零点, 编码器计数) */
#define DRAW_ANGLE       1455000   /* 到底 (满弓) 目标角 */
#define DRAW_IDLE_ANGLE  80000     /* 待机位目标角 */

/* 方向约定: +1 = totalAngle 增大方向。
 * 左电机 drawback=顺时针, reset=逆时针; 右电机与之镜像。
 * 若实际接线导致顺/逆时针反了, 翻转下列符号即可。 */
#define DRAW_LEFT_BACK_DIR    (-1)
#define DRAW_RIGHT_BACK_DIR   1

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
    DRAW_HOLD,      /* 满弓保持: 等发射舵机归位后再返回 */
    DRAW_RESET,     /* 复位 (与换弹并行) */
} DrawPhase_t;

extern DrawPhase_t draw_phase;  /* 当前 draw 阶段 */
extern uint8_t      Draw_Done;  /* 1 = draw 复位完成 */
extern uint8_t      Draw_ZeroDone; /* 1 = 上电标零完成 */
extern uint8_t      Draw_ZeroTimeout; /* 1 = 标零超时, 已强制输出 0 停机 */

#endif // __DRAW_H
