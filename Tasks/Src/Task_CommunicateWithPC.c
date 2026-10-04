#include "Task_CommunicateWithPC.h"

/* 状态帧回传周期(ms): 即使没有收到命令帧也按该周期回传, 见下方说明 */
#define USBCOM_TX_PERIOD_MS  20

/**
 * @Data   2023.10.09
 * @brief  usb接收任务
 * @param  void
 * @retval void
 *
 * @note   收发都放在本任务里:
 *         - 收到命令帧(25 字节)就解算到 ControlMes;
 *         - 无论本周期有没有收到命令, 都回传一帧状态帧(9 字节)。
 *         不写成"收到才回"是因为上位机的 decode 要等 is_stationary,
 *         若双方都在等对方先发, 会互相死等。
 */
void USBCommunicateTask_Receive(void const *argument)
{
	uint8_t UpperCom_Receive_Buffer[UpperCom_MAX_BUF];
	(void)argument;

	for (;;)
	{
		/* 超时也往下走, 不阻塞在这里等命令帧 */
		if (xQueueReceive(Communicate_ReceivefromPCHandle, UpperCom_Receive_Buffer,
		                  pdMS_TO_TICKS(USBCOM_TX_PERIOD_MS)) == pdPASS)
		{
			UpperCom_Receive_From_Up(UpperCom_Receive_Buffer);
		}

		/* 回传 is_stationary; 上一次没发完时本帧由 UpperCom_To_Up 内部丢弃 */
		UpperCom_To_Up();
	}
}
