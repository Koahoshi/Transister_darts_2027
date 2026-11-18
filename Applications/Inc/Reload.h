#ifndef __RELOAD_H
#define __RELOAD_H

#include "main.h"
#include "typedef.h"
#include "BSP_Can.h"
#include "BSP_Delay.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Extern_Handles.h"
#include "G6220_Motor.h"
#include "Servo.h"


void Gimbal_Init(void);
void Reload(void);
void G6220_Set_Rate(void);
void G6220_BootZero(void);            /* 上电归零: 与第四次发射后回零同一斜坡速度 */
void Reload_Rotate_Step(void);        /* 逆时针一步 +60° */
void Reload_Rotate_Back_Step(void);   /* 顺时针一步 -60° (第 3 次换弹舵机3 收回后) */
void G6220_To_Zero(void);
void G6220_TorqueCalc(void);
uint8_t Reload_Reached(void);
uint32_t ReloadServoChannel(uint16_t order);   /* 换弹序号 -> TIM1 通道映射 */
uint32_t ReloadServoAngle(uint16_t order);
uint32_t ReloadEleGPIO(uint16_t order);

extern uint8_t Reload_Done;   /* 1 = 换弹完成 */
extern uint8_t Left_num;      /* 当前通电的电磁铁数量 (3~0), 重力补偿和调试模拟都用它 */

/* 调试开关: 置 1 后只操作 G6220 (摇杆点动 / s2 存零点),
 * 拉弓、发射、换弹状态机全部不跑。调试器里直接改变量, 不用重新编译。 */
extern volatile uint8_t reload_debug;


typedef enum
{
    RELOAD_IDLE = 0,
    RELOAD_MOVE,      /* 目标已下发, 等电机走到位 */
    RELOAD_SERVO_MOVE,
    RELOAD_ELE,
    RELOAD_SERVO_DONE,     
    RELOAD_WAIT,      /* 舵机回位后等待 */
    RELOAD_TO_ZERO,   /* 整圈走完后: 缓慢斜坡反转回零点 */
} ReloadPhase_t;




#endif // __RELOAD_H
