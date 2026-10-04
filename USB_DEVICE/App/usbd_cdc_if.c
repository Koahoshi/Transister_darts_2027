/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include <string.h>
#include "Extern_Handles.h"            /* Communicate_ReceivefromPCHandle 队列句柄 */
#include "Protocol_UpperComputer.h"    /* UpperCom_MAX_BUF 帧长度常量 */
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* 上位机帧转发缓冲(长度与队列项大小 UpperCom_MAX_BUF=25 一致) */
static uint8_t UpperCom_RxFrame[UpperCom_MAX_BUF];

/* 字节流暂存: USB 回调是"一次给一段字节", 与帧边界无关。
 * 需要容纳 上一帧残留(<25B) + 单次回调最多一包(USB FS bulk 上限 64B), 128 足够。 */
#define UPPERCOM_STREAM_BUF 128
static uint8_t  UpperCom_Stream[UPPERCOM_STREAM_BUF];
static uint16_t UpperCom_StreamLen = 0;

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
/* 上位机字节流 -> 完整帧的重组(分包/粘包处理), 实现见文件末尾 */
static uint8_t UpperCom_IsFrameAt(const uint8_t *p);
static void    UpperCom_ExtractFrames(BaseType_t *woken);
static void    UpperCom_FeedBytes(const uint8_t *data, uint16_t len);
/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  /* 按字节流处理: 不假设一次回调恰好是一帧, 重组交给 UpperCom_FeedBytes */
  UpperCom_FeedBytes(Buf, (uint16_t)*Len);

  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  /* USER CODE END 7 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_FS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @brief  判断 p 处是否是一帧完整合法的上位机命令帧
  * @note   先比帧头/版本/载荷长度这类固定字节(便宜), 再算 CRC(贵)。
  *         CRC 必须参与判定: 只靠帧头的话, 载荷数据里偶然出现 0x42 0x52
  *         就会被当成帧边界, 把后面整段流切歪。
  */
static uint8_t UpperCom_IsFrameAt(const uint8_t *p)
{
  if (p[0] != 0x42 || p[1] != 0x52 ||
      p[2] != UpperCom_Version || p[3] != UpperCom_Payload_Size)
    return 0;
  return Verify_CRC8_Check_Sum((unsigned char *)p, UpperCom_MAX_BUF);
}

/**
  * @brief  从暂存区头部开始逐字节找帧, 凑齐且合法的帧入队
  * @note   凑不满一帧就原样留着, 等后续字节补齐。
  *         帧不合法的位置只前移一个字节重新对齐(不是跳一整帧),
  *         这样粘包错位、半路插入垃圾、帧被破坏都能自动重新同步。
  *         提取完暂存区里只会剩下不足一帧的残留(<25B)。
  */
static void UpperCom_ExtractFrames(BaseType_t *woken)
{
  uint16_t pos = 0;

  while ((uint16_t)(UpperCom_StreamLen - pos) >= UpperCom_MAX_BUF)
  {
    if (UpperCom_IsFrameAt(&UpperCom_Stream[pos]))
    {
      memcpy(UpperCom_RxFrame, &UpperCom_Stream[pos], UpperCom_MAX_BUF);
      xQueueSendToBackFromISR(Communicate_ReceivefromPCHandle, UpperCom_RxFrame, woken);
      pos = (uint16_t)(pos + UpperCom_MAX_BUF);
    }
    else
    {
      pos++;   /* 这一字节不是帧头(或帧不合法), 前移重新对齐 */
    }
  }

  /* 丢掉已扫描过的字节, 尾部不足一帧的残留留下 */
  if (pos > 0)
  {
    memmove(UpperCom_Stream, UpperCom_Stream + pos, (size_t)(UpperCom_StreamLen - pos));
    UpperCom_StreamLen = (uint16_t)(UpperCom_StreamLen - pos);
  }
}

/**
  * @brief  把 USB 回调收到的一段字节喂进重组器, 提取出完整帧后入队
  * @param  data/len 本次回调收到的字节(与帧边界无关)
  * @note   在 USB 中断里调用。分包(一帧被拆到多次回调)与粘包(一次回调含多帧)
  *         都在这里消化。按暂存区剩余空间分片喂入, 而不是把超长输入截断丢弃 ——
  *         USB FS 单包上限 64B 远小于暂存区, 正常用不到分片, 这里只是不留静默丢数据的路。
  *         队列满时 xQueueSendToBackFromISR 自己丢帧, 不会阻塞中断。
  */
static void UpperCom_FeedBytes(const uint8_t *data, uint16_t len)
{
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  while (len > 0)
  {
    uint16_t space = (uint16_t)(UPPERCOM_STREAM_BUF - UpperCom_StreamLen);
    uint16_t take;

    if (space == 0)   /* 兜底: 提取后残留必然不足一帧, 正常到不了这里 */
    {
      UpperCom_StreamLen = 0;
      space = UPPERCOM_STREAM_BUF;
    }

    take = (len < space) ? len : space;
    memcpy(UpperCom_Stream + UpperCom_StreamLen, data, take);
    UpperCom_StreamLen = (uint16_t)(UpperCom_StreamLen + take);
    data += take;
    len  = (uint16_t)(len - take);

    UpperCom_ExtractFrames(&xHigherPriorityTaskWoken);
  }

  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
