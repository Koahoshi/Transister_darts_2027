/**
 * @file Collision.h
 * @brief 碰撞开关 (YL-99 微动) —— 上电标零撞板检测
 *        模块特性: 无碰撞 OUT 输出高电平, 碰撞 OUT 输出低电平
 *        两个开关分别装在 6020 Yaw 轴和 2006 Pitch 轴的行程端点上。
 */
#ifndef __COLLISION_H
#define __COLLISION_H

#include "main.h"

#define COLLISION_PORT        GPIOF
#define COLLISION_YAW_PIN     GPIO_PIN_0    /* PF0: 6020 Yaw 轴限位 */
#define COLLISION_PITCH_PIN   GPIO_PIN_1    /* PF1: 2006 Pitch 轴限位 */

/* 下标即轴名, 与 Collision_Flag 的下标一致 */
typedef enum
{
    COLLISION_YAW = 0,   /* 6020 偏航轴 */
    COLLISION_PITCH,     /* 2006 俯仰轴 */
    COLLISION_NUM,
} CollisionName_e;

/* 消抖帧数 (2ms/帧): 2 帧 = 4ms。微动开关抖动约 1~2ms, 2 帧够用且响应快。
 * 别调大: 消抖越久 = 撞板后电机多顶一会儿, 标零重复性越差。 */
#define COLLISION_DEBOUNCE_CNT  2

extern uint8_t Collision_Flag[COLLISION_NUM];   /* 1 = 已撞到 */

void Collision_Init(void);
void Collision_Handle(void);                    /* 2ms 周期调用 */

#endif /* __COLLISION_H */
