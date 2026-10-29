/**
 * @file    SBUS.h
 * @brief   天地飞 ET07 遥控器 SBUS 驱动 (飞镖)
 *
 * ET07 只输出标准 16 通道 SBUS 帧里的前 10 路 (ch1~ch10)。
 * 本驱动把飞镖用遥控器控制的所有功能映射到这 10 路里:
 *   Yaw 微调   <- 右摇杆上下
 *   Pitch 微调 <- 左摇杆上下
 *   G6220 点动 <- 右摇杆左右   (仅调试用)
 *   发射/卸弓  <- 三档开关
 *   G6220 存零 <- 三档开关     (仅调试用)
 *
 * 输出保持 SBUS 原生量纲 (中值 992, 摇杆约 ±671), 不做任何 "换算成别的
 * 遥控器量程" 的处理; 如果手感/速度需要调整, 请改 Aiming.c 里的
 * AIM_YAW_WHEEL_SCALE / AIM_PITCH_WHEEL_SCALE, 而不是在这里缩放。
 */

#ifndef __SBUS_H
#define __SBUS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h" // 引入STM32 HAL库定义

/* Public Defines ------------------------------------------------------------*/

/* ============ 飞镖功能 -> ET07 通道映射 ============
 * sbus_raw.ch[] 下标 = 通道号 - 1, ET07 只输出 ch[0]~ch[9]:
 *   ch[0] J1 右摇杆左右   ch[1] J3 左摇杆上下
 *   ch[2] J2 右摇杆上下   ch[3] J4 左摇杆左右
 *   ch[4] SA   ch[5] SB   ch[6] SC   ch[7] SD   ch[8] SE   ch[9] SF
 * 注意: 不要映射到 ch[10] 及以上, ET07 不输出那些通道。
 */
#define SBUS_CH_YAW          2u   /* Yaw 微调:   右摇杆上下 */
#define SBUS_CH_PITCH        1u   /* Pitch 微调: 左摇杆上下 */
#define SBUS_CH_JOG          0u   /* G6220 点动: 右摇杆左右 */
#define SBUS_CH_SW1          4u   /* 发射/卸弓:  三档开关 SA */
#define SBUS_CH_SW2          5u   /* G6220 存零: 三档开关 SB */

/* 方向反了就把对应宏改成 1, 不用改逻辑 */
#define SBUS_CH_YAW_INVERT    0
#define SBUS_CH_PITCH_INVERT  0
#define SBUS_CH_JOG_INVERT    0
#define SBUS_SW1_INVERT       0   /* 若 SA 上/下与预期相反, 置 1 */
#define SBUS_SW2_INVERT       0

/* ============ 开关档位 ============
 * 1=低端, 2=中档, 3=高端 (与原始三档映射一致, 不再套用其他遥控器的档位编号) */
#define SBUS_SW_LOW         ((uint8_t)1)
#define SBUS_SW_MID         ((uint8_t)2)
#define SBUS_SW_HIGH        ((uint8_t)3)

/* ============ SBUS 原始值标定 ============ */
#define SBUS_MIN_VALUE    ((uint16_t)321)   /* 摇杆/开关低端 */
#define SBUS_MAX_VALUE    ((uint16_t)1663)  /* 摇杆/开关高端 */
#define SBUS_MID_VALUE    ((uint16_t)992)   /* 摇杆/开关中值 */

/* 摇杆死区 (SBUS 原始单位), 防止摇杆不回中导致目标角缓慢漂移 */
#define SBUS_STICK_DEADZONE  ((int16_t)10)

/* 三档开关判档带宽: |raw - MID| <= 带宽 -> 中档, 两侧 -> 高/低档。
 * 比摇杆死区宽, 用来兼容不同遥控器端点不是整 321/1663 的情况。 */
#define SBUS_SWITCH_BAND     ((uint16_t)150)

// SBUS每帧数据大小为25字节
#define SBUS_DATA_SIZE 25.0f

// SBUS 失控保护：超过该时长未收到有效帧则判定信号丢失（摇杆自动回零）
#define SBUS_LINK_TIMEOUT_MS 100U

/* Public Structs ------------------------------------------------------------*/

/**
 * @brief SBUS解码后的飞镖遥控数据 (SBUS 原生量纲)
 */
typedef struct {
  int16_t yaw;    // Yaw 微调量: 原始值 - 中值, 约 -671 ~ +671, 中值已做死区
  int16_t pitch;  // Pitch 微调量: 同上
  int16_t jog;    // G6220 点动量: 同上
  uint8_t s1;     // 发射/卸弓三档: SBUS_SW_LOW / SBUS_SW_MID / SBUS_SW_HIGH
  uint8_t s2;     // G6220 存零三档
  uint8_t valid;  // 1=最近一帧有效且链路正常
} SBUS_RevPack_t;

/* Public Variables ----------------------------------------------------------*/

// 解码结果, 控制层直接读这个结构体
extern SBUS_RevPack_t sbus_rx_data;

extern UART_HandleTypeDef *sbus_huart; // 保存SBUS所使用的UART句柄

/* Public Function Prototypes ------------------------------------------------*/

/**
 * @brief 初始化SBUS接收
 * @note  此函数应在初始化阶段调用一次。
 * @param huart 指向目标UART的句柄 (本工程为 &huart3, 100000 8E2)
 */
void SBUS_Init(UART_HandleTypeDef *huart);

/**
 * @brief SBUS数据处理函数
 * @note  应在控制周期里周期调用 (本工程 2ms 一次)。无新帧时只做链路检查。
 */
void SBUS_Handle(void);
void SBUS_RX_Callback_Handler(uint16_t size);
void SBUS_Open();

/**
 * @brief 检查遥控器链路是否丢失（超过 SBUS_LINK_TIMEOUT_MS 无有效帧）
 * @retval 1=信号丢失，0=链路正常
 */
uint8_t SBUS_IsLinkLost(void);

#ifdef __cplusplus
}
#endif

#endif // __SBUS_H
