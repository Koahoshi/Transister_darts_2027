/**
 * @file DJI_VT13.c
 * @author MOON
 * @brief
 * @version 1.0
 * @date 2025-10-23
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "DJI_VT13.h"

extern uint32_t HAL_GetTick(void);
VTM_Frame DJI_VT13_Data;
RemoteData_t RemoteData;            // 遥控器控制数据全局实例（替代原 ControlMes）
uint8_t DJI_VT13_RX_Buf[VTM_FRAME_LEN];
uint8_t DJI_VT13_RX_Finish;
static int RampRate_ForwardBack = 20; // 斜坡函数叠加值
static int RampRate_LeftRight = 20;   // 斜坡函数叠加值



KeyDetect_t btn_right_detect;
KeyDetect_t btn_left_detect;
KeyDetect_t btn_pasue_detect;

/**
 * @brief  DJI_VT13初始化，开启接收空闲中断
 * @param  void
 * @retval void
 */
void DJI_VT13_Init(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, DJI_VT13_RX_Buf, sizeof(DJI_VT13_RX_Buf));
}

/* 从 bit 流中提取任意位段（小端位序：bit0 是 byte0 的 LSB） */
static uint32_t get_bits_le(const uint8_t *bytes, uint32_t bit_off, uint8_t bit_len)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < bit_len; ++i)
    {
        uint32_t bi = bit_off + i;
        uint8_t byte_idx = (uint8_t)(bi >> 3);
        uint8_t bit_idx = (uint8_t)(bi & 7u); // 0 = LSB
        uint8_t bit = (bytes[byte_idx] >> bit_idx) & 0x01u;
        v |= ((uint32_t)bit) << i; // 低位在前（LE）
    }
    return v;
}

void KeyDetect_Update(KeyDetect_t *key, uint8_t current_state)
{
    uint32_t now = HAL_GetTick();

    key->short_press_flag = 0;
    key->long_press_flag = 0;
    key->press_flag = 0;

    // ---- 按下瞬间 ----
    if (current_state == 1 && key->last_state == 0)
    {
        key->press_time = now;
        key->long_press_report = 0;
    }

    // ---- 持续按下 ----
    if (current_state == 1 && key->last_state == 1)
    {
        uint32_t duration = now - key->press_time;

        // 满足有效按下条件
        if (duration >= PRESS_THRESHOLD)
        {
            key->press_flag = 1;
        }

        // 检测长按
        if (duration >= LONG_PRESS_THRESHOLD && key->long_press_report == 0)
        {
            key->long_press_flag = 1;
            key->long_press_report = 1;
        }
    }

    // ---- 松开瞬间 ----
    if (current_state == 0 && key->last_state == 1)
    {
        uint32_t duration = now - key->press_time;

        // 松开前若时间较短，视为短按
        if (duration < SHORT_PRESS_THRESHOLD)
        {
            key->short_press_flag = 1;
        }
    }

    key->last_state = current_state;
    key->key_state = current_state;
}

void DJI_VT13_Handle(void)
{

    if (DJI_VT13_RX_Finish == 1)
    {
        DJI_VT13_RX_Finish = 0;

        DJI_VT13_Data.header_ok = (DJI_VT13_RX_Buf[0] == VTM_HEADER0) && (DJI_VT13_RX_Buf[1] == VTM_HEADER1);
        if (!DJI_VT13_Data.header_ok)
            return;

        uint32_t off = 16;
        DJI_VT13_Data.ch[0] = (int16_t)get_bits_le(DJI_VT13_RX_Buf, off + 0, 11) - 1024;  // 右手左右
        DJI_VT13_Data.ch[1] = (int16_t)get_bits_le(DJI_VT13_RX_Buf, off + 11, 11) - 1024; // 右手前后
        DJI_VT13_Data.ch[2] = (int16_t)get_bits_le(DJI_VT13_RX_Buf, off + 22, 11) - 1024; // 左手前后
        DJI_VT13_Data.ch[3] = (int16_t)get_bits_le(DJI_VT13_RX_Buf, off + 33, 11) - 1024; // 左手左右

        DJI_VT13_Data.mode = (VTM_ModeSwitch)get_bits_le(DJI_VT13_RX_Buf, 60, 2);
        DJI_VT13_Data.pause = (uint8_t)get_bits_le(DJI_VT13_RX_Buf, 62, 1);
        DJI_VT13_Data.btn_left = (uint8_t)get_bits_le(DJI_VT13_RX_Buf, 63, 1);
        DJI_VT13_Data.btn_right = (uint8_t)get_bits_le(DJI_VT13_RX_Buf, 64, 1);

        DJI_VT13_Data.wheel = (int16_t)get_bits_le(DJI_VT13_RX_Buf, 65, 11) - 1024;
        DJI_VT13_Data.trigger = (uint8_t)get_bits_le(DJI_VT13_RX_Buf, 76, 1);


        /**************************** control code ****************************/

        // 正常遥控
        if (DJI_VT13_Data.mode == VTM_MODE_N)
        {
            /******************************遥控器数值传递******************************/
            // 底盘运动控制
            RemoteData.x_velocity = -DJI_VT13_Data.ch[2];
            RemoteData.y_velocity = -DJI_VT13_Data.ch[3];

            // 云台运动控制
            RemoteData.AutoAimFlag = TURN_OFF;
            RemoteData.pitch_velocity = DJI_VT13_Data.ch[1]*0.8;
            RemoteData.yaw_velocity = DJI_VT13_Data.ch[0];
            RemoteData.rotation_velocity = -DJI_VT13_Data.wheel;

            KeyDetect_Update(&btn_right_detect, DJI_VT13_Data.btn_right);
            KeyDetect_Update(&btn_left_detect, DJI_VT13_Data.btn_left);
            KeyDetect_Update(&btn_pasue_detect, DJI_VT13_Data.pause);


        }
    }
}
