/**
 * @file Task_CanReceive.c
 * @author MOON
 * @brief
 * @version 0.1
 * @date 2021-03-30
 *
 * @copyright Copyright (c) 2021
 *
 */
#include "Task_CanReceive.h"

/**
 * @Data   2021-03-28
 * @brief  can1接收任务
 * @param  void
 * @retval void
 */
void Can1Receives(void const *argument)
{
  Can_Export_Data_t Can_Export_Data;
  uint32_t ID;
  for (;;)
  {
    xQueueReceive(CAN1_ReceiveHandle, &Can_Export_Data, portMAX_DELAY);
    ID = Can_Export_Data.CAN_RxHeader.StdId;

    if (ID == G6220_READID_MASTER)   // G6220 反馈帧 (CAN ID = 电机 Slave ID 0x01)
    {
      G6220_getInfo(Can_Export_Data);
    }
    else if (ID == M2006_PITCH_ID) // M2006 Pitch 反馈帧 (0x207, 已改挂 CAN1)
    {
      M2006_FUN.M2006_getInfo(Can_Export_Data);
    }
				
  }
}

/**
 * @Data   2021-03-28
 * @brief  can2接收任务
 * @param  void
 * @retval void
 */
void Can2Receives(void const *argument)
{
  Can_Export_Data_t Can_Export_Data;
  uint32_t ID;
  for (;;)
  {
    xQueueReceive(CAN2_ReceiveHandle, &Can_Export_Data, portMAX_DELAY);
    ID = Can_Export_Data.CAN_RxHeader.StdId;
    if(ID >= M3508_READID_START && ID<= M3508_READID_END){
      M3508_getInfo(Can_Export_Data);
    }
    else if (ID == M6020_YAW_ID) // M6020 Yaw 反馈帧 (0x205, 已改挂 CAN2)
    {
      M6020_Fun.M6020_getInfo(Can_Export_Data);
    }
  }
}
