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



void Robot_Control(void const *argument)
{
    portTickType xLastWakeTime;                        // 记录任务上次唤醒的时间点，用于精确周期控制。
    const TickType_t TimeIncrement = pdMS_TO_TICKS(2); // 每2毫秒进入数据发送

    G6220_Enable();        // 使能G6220电机
    // DJI_VT13_Init();       // 初始化DJI_VT13遥控器
    Aiming_Init();         // 初始化瞄准模块

    vTaskDelay(pdMS_TO_TICKS(100)); // 等使能+零点写入(flash)完成, 期间不发位置指令, 避免上电冲回掉电前位置
    
    xLastWakeTime = xTaskGetTickCount(); // 延时后再对齐周期起点
    for (;;)
    {
        // DJI_VT13_Handle(); // 处理DJI_VT13遥控器数据
        Aiming_Yaw();
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 0); // 设置通道1的角度为180度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 90); // 设置通道1的角度为90度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 180); // 设置通道1的角度为180度
        // delay_ms(1000); // 延时1秒
        // ServoSetAngle(&htim1, TIM_CHANNEL_1, 90); // 设置通道1的角度为90度
        // delay_ms(1000); // 延时1秒


        // static uint32_t last_reload = 0;

        //  /****************整合电流数据***************/
        //  uint8_t data1[8], data2[8];
        //  if ((xTaskGetTickCount() - last_reload) >= pdMS_TO_TICKS(2000))
        //  {
        //      last_reload = xTaskGetTickCount();
        //      G6220_Save_Pos_Zero();
        //  }
        // Reload(); // 换弹测试
        // G6220_setParameter(G6220s_Row.outPosition, G6220s_Row.outSpeed, G6220s_Row.outKp, G6220s_Row.outKd, G6220s_Row.outTorque, data2);

        // /****************发送电流数据***************/

        // CAN_SendData(CAN_SendHandle, &hcan1, CAN_ID_STD, G6220_SENDID_MIT, data2);
        // /****************发送电流数据 end***************/
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}
