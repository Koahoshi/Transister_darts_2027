/**
 * @file DJI_VT13.h
 * @author MOON
 * @brief
 * @version 1.0
 * @date 2025-10-23
 *
 * @copyright Copyright (c) 2025
 *
 */

#ifndef DJI_VT13_H
#define DJI_VT13_H

#include <stdint.h>
#include <stdbool.h>
#include "usart.h"


#define VTM_FRAME_LEN 21u
#define VTM_HEADER0 0xA9
#define VTM_HEADER1 0x53
#define PRESS_flag_YES 1
#define PRESS_flag_NO 0
#define TURN_ON 1
#define TURN_OFF 0

#define PRESS_THRESHOLD 10        // 按键阈值
#define SHORT_PRESS_THRESHOLD 300 // 短按阈值
#define LONG_PRESS_THRESHOLD 800 // 长按阈值
typedef struct
{
    uint8_t key_state;         // 当前状态
    uint8_t last_state;        // 上一次状态
    uint32_t press_time;       // 按下时刻
    uint8_t short_press_flag;  // 短按标志位
    uint8_t long_press_flag;   // 长按事件标志
    uint8_t long_press_report; // 防止长按重复触发
    uint8_t press_flag;        // 按下标志位
} KeyDetect_t;

typedef enum
{
    VTM_MODE_C = 0, // C 档
    VTM_MODE_N = 1, // N 档
    VTM_MODE_S = 2  // S 档
} VTM_ModeSwitch;

/* 完整解析结果 */
typedef struct
{
    /* 11-bit 通道：范围 364..1684，居中 1024 */
    int16_t ch[4]; // ch0..ch3

    /* 挡位、按键 */
    VTM_ModeSwitch mode; // 0=C,1=N,2=S
    uint8_t pause;       // 0/1
    uint8_t btn_left;    // 自定义左键 0/1
    uint8_t btn_right;   // 自定义右键 0/1

    /* 拨轮 11-bit */
    int16_t wheel; // 364..1684

    /* 扳机 */
    uint8_t trigger; // 0/1

    /* 帧头校验通过标志 */
    bool header_ok;
} VTM_Frame;

/* 遥控器解析后的控制数据，供底盘/云台等模块使用（替代原 ControlMes） */
typedef struct
{
    int16_t x_velocity;          // 底盘前后速度
    int16_t y_velocity;          // 底盘左右速度
    uint8_t AutoAimFlag;         // 自瞄标志位 TURN_OFF / TURN_ON
    float   pitch_velocity;      // 云台俯仰速度
    int16_t yaw_velocity;        // 云台偏航速度
    int16_t rotation_velocity; // 拨轮自旋速度
} RemoteData_t;

void DJI_VT13_Init(void);
void DJI_VT13_Handle(void);

extern VTM_Frame DJI_VT13_Data;
extern RemoteData_t RemoteData;
extern uint8_t DJI_VT13_RX_Buf[VTM_FRAME_LEN];
extern uint8_t DJI_VT13_RX_Finish;

#endif /* VTM_FRAME_H */
