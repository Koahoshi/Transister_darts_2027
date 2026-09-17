/**
 * @file M3508_Motor.h
 * @author MOON
 * @brief
 * @version 0.1
 * @date 2024-12-20
 *
 * @copyright Copyright (c) 2023
 *
 */
#ifndef __M3508_MOTOR_H
#define __M3508_MOTOR_H

#include "PID.h"
#include "can.h"
#include "typedef.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* 记录M3508各个电机ID
 */
#define M3508_SENDID_Draw 0x200
#define M3508_READID_START 0x201
#define M3508_READID_END 0x203
#define M3508_MaxOutput 16384           // 发送给电机的最大控制值
#define M3508_CurrentRatio 819.2f       // 16384/20A = 819.2->1A
#define M3508_ReductionRatio 3591 / 187 // 3508电机减速比

/************3508电机函数声明**********/
void M3508_getInfo(Can_Export_Data_t RxMessage);
void M3508_setCurrent(int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4, uint8_t *data);
/**
 * @brief  用以区别3508电机数组各个元素的归属
 * @param
 */
typedef enum
{
    Draw_Left = 0,
    Draw_Right,
    TotalNum,
} M3508_MotorName;

typedef struct
{
    uint16_t realAngle;       // 读回来的机械角度
    int16_t realSpeed;        // 读回来的速度
    int16_t realCurrent;      // 读回来的实际电流
    uint8_t temperture;       // 读回来的电机温度
    int16_t targetSpeed;      // 目标速度
    int32_t targetAngle;      // 目标角度
    uint16_t lastAngle;       // 上次的角度
    int32_t totalAngle;       // 累积总共角度
    int32_t zeroAngle;        // 标零撞板位置 (新零点基准, 有效位置 = totalAngle - zeroAngle)
    int16_t turnCount;        // 转过的圈数
    int16_t outCurrent;       // 输出电流
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} M3508s_t;

extern M3508s_t M3508_Array[TotalNum];

#endif /*__M3508_MOTOR_H*/
