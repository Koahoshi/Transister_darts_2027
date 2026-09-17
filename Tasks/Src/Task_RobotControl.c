/**
 * @file Task_RobotControl.c
 * @author MOON
 * @brief
 * @version 0.1
 * @date 2023-08-30
 *
 * @copyright Copyright (c) 2021
 *
 */

#include "Task_RobotControl.h"
#include "DJI_VT13.h"
#include "Draw.h"
#include "M3508_Motor.h"



void Robot_Control(void const *argument)
{
    portTickType xLastWakeTime;                        // 记录任务上次唤醒的时间点，用于精确周期控制。
    const TickType_t TimeIncrement = pdMS_TO_TICKS(2); // 每2毫秒进入数据发送

    Gimbal_Init(); // 初始化换弹机构
    // DJI_VT13_Init();       // 初始化DJI_VT13遥控器
    Aiming_Init();         // 初始化瞄准模块
    Draw_Init();           // 初始化拉弓双环PID

    vTaskDelay(pdMS_TO_TICKS(500)); // 等使能+零点写入(flash)完成, 期间不发位置指令, 避免上电冲回掉电前位置
    
    xLastWakeTime = xTaskGetTickCount(); // 延时后再对齐周期起点
    for (;;)
    {
        // DJI_VT13_Handle(); // 处理DJI_VT13遥控器数据
        DT7_Handle();
        Aiming_Yaw();
        Aiming_Pitch();
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 0); // 设置通道1的角度为0度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 90); // 设置通道1的角度为90度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 180); // 设置通道1的角度为180度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 90); // 设置通道1的角度为90度
        // delay_ms(1000); // 延时1秒
         /****************整合电流数据***************/
         uint8_t data1[8], data2[8];


        /* 上电先标零: 两电机撞平行板找零点, 完成后才进入正常拉弓/发射 */
        if (!Draw_ZeroDone)
        {
            Draw_SetZero();   /* 自行写入两电机 outCurrent 并检测撞板 */
        }
        else
        {
            Shoot();
            M3508_Array[Draw_Left].outCurrent  = Draw_CascadeCtrl(&M3508_Array[Draw_Left],  Draw_Left);
            M3508_Array[Draw_Right].outCurrent = Draw_CascadeCtrl(&M3508_Array[Draw_Right], Draw_Right);
        }

        G6220_setParameter(G6220s_Row.outPosition, G6220s_Row.outSpeed, G6220s_Row.outKp, G6220s_Row.outKd, G6220s_Row.outTorque, data2);
        M3508_setCurrent(M3508_Array[Draw_Left].outCurrent, M3508_Array[Draw_Right].outCurrent, 0, 0, data1);
        /****************发送电流数据***************/

        CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, G6220_SENDID_MIT, data2);

        /* M3508 拉弓电机电流 (CAN2, 0x200) */

        CAN_SendData(CAN_SendHandle, &hcan2, CAN_ID_STD, M3508_SENDID_Draw, data1);
        /****************发送电流数据 end***************/
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}
