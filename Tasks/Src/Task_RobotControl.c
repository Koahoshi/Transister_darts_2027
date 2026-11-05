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




void Robot_Control(void const *argument)
{
    portTickType xLastWakeTime;                        // 记录任务上次唤醒的时间点，用于精确周期控制。
    const TickType_t TimeIncrement = pdMS_TO_TICKS(2); // 每2毫秒进入数据发送
    vTaskDelay(pdMS_TO_TICKS(1500));
    Gimbal_Init(); // 初始化换弹机构
    // DJI_VT13_Init();       // 初始化DJI_VT13遥控器
    Aiming_Init();         // 初始化瞄准模块
    Draw_Init();

    vTaskDelay(pdMS_TO_TICKS(500)); // 等使能+零点写入(flash)完成, 期间不发位置指令, 避免上电冲回掉电前位置
    
    xLastWakeTime = xTaskGetTickCount(); // 延时后再对齐周期起点
    for (;;)
    {
         /****************整合电流数据***************/
         uint8_t data1[8], data2[8];
        // DJI_VT13_Handle(); // 处理DJI_VT13遥控器数据
        DT7_Handle();
        Collision_Handle();

        /* 上电先标零: 两轴撞微动开关找零点, 完成后才进入正常瞄准 */
        if (!Aiming_ZeroDone)
        {
            Aiming_SetZero();
        }
        else
        {
            Aiming_Yaw();
            Aiming_Pitch();
        }




        /* 上电归零: 从实际角按第四次发射后回零的斜坡速度走到 0, 走完前优先占用 6220 目标 */
        G6220_BootZero();

        if (reload_debug)
        {
            /* 调试模式: 只操作 6220 (右摇杆点动 / s2 存零点),
             * 拉弓、发射、换弹状态机全部不跑, 拉弓电机电流保持 0 */
            G6220_Debug();
        }
        else
        {
            /* 上电先标零: 两电机撞平行板找零点, 完成后才进入正常拉弓/发射 */
            if (!Draw_ZeroDone)
            {
                Draw_SetZero();
            }
            else
            {
                Shoot();
                Draw();     /* 拉弓状态机: 上电自动拉弓一次 + 发射流程里推进 */
                De_Shoot(); /* 卸弓状态机: s1 由 3 拨到 2 时请求, 只改 targetAngle, 必须在 Draw() 之后 */
                M3508_Array[Draw_Left].outCurrent  = Draw_CascadeCtrl(&M3508_Array[Draw_Left],  Draw_Left);
                M3508_Array[Draw_Right].outCurrent = Draw_CascadeCtrl(&M3508_Array[Draw_Right], Draw_Right);
            }
            //G6220_Debug();
        }
        G6220_TorqueCalc();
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
