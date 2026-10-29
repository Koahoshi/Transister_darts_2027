#include "BSP_Usart.h"

/* Extern C wrappers from remote_control.cpp */
extern void Rc_SbusToRc(void);
extern uint8_t* Rc_GetSbusBuf(void);

/***************用户数据声明****************/
Usart_Data_t Usart_Data = Usart_DataGroundInit;
#undef Usart_DataGroundInit

/**
 * @brief  接收空闲回调
 * @param  void
 * @retval void
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    
    if (huart->Instance == USART6)
    {
        // DJI_VT13遥控器
        DJI_VT13_RX_Finish = 1; // 已接受完一包数据

		}
    if(huart->Instance == USART3){
        /* 遥控器接收: 天地飞 ET07 (SBUS), 取代原 DT7/DBUS */
        SBUS_RX_Callback_Handler(Size);
    }

}

