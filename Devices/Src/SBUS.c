/**
 * @file    SBUS.c
 * @brief   天地飞 ET07 遥控器 SBUS 驱动 (飞镖)
 *
 * 保留原 ET16S 驱动的鲁棒接收部分 (DMA 双缓冲 / 帧头帧尾校验 /
 * 遥控器 failsafe 帧过滤 / 链路超时), 去掉四足机器人专用的大地坐标
 * 与步态通道映射, 换成飞镖需要的 3 个模拟量 + 2 个三档开关。
 *
 * 本文件完全独立, 不引用其他遥控器驱动的类型和宏, 输出就是 SBUS
 * 原生量纲 (中值 992, 摇杆约 ±671)。控制层直接读 sbus_rx_data,
 * 量程/手感要调就改 Aiming.c 里的 AIM_YAW_WHEEL_SCALE / AIM_PITCH_WHEEL_SCALE。
 */

#include "SBUS.h"
#include <string.h> // for memcpy

/* Private Types -------------------------------------------------------------*/

// 用于存放解析后的16通道11位原始数据 (ET07 只填前 10 路)
typedef struct {
  uint16_t ch[16];
} SBUS_RawData_t;

// 开关两帧确认: SBUS 无 CRC, 摇杆/开关被震动干扰时可能解出错误档位,
// 必须连续两帧一致才发布, 避免误触发发射。
typedef struct {
  uint8_t candidate;
  uint8_t count;
  uint8_t value;
} SwitchDebounce_t;

/* Private Variables ---------------------------------------------------------*/

UART_HandleTypeDef *sbus_huart = NULL; // 保存SBUS所使用的UART句柄

static SBUS_RawData_t sbus_raw;         // 存放解析后的原始数据
static volatile uint8_t sbus_rx_completed = 0; // 接收完成标志
static uint8_t dma_rx_buf[25];          // 缓冲区1: DMA硬件接收专用
static uint8_t sbus_decode_buf[25];     // 缓冲区2: 主循环解码专用
static volatile uint32_t sbus_last_frame_tick = 0; // 最后有效帧时间戳(ms)

static SwitchDebounce_t s1_debounce;
static SwitchDebounce_t s2_debounce;
static const uint8_t SWITCH_CONFIRM_FRAMES = 2U;

/* Public Variables ----------------------------------------------------------*/

SBUS_RevPack_t sbus_rx_data;

/* Private Function Prototypes -----------------------------------------------*/

static int16_t sbus_axis_to_value(uint16_t raw, uint8_t invert);
static uint8_t sbus_switch_to_level(uint16_t raw, uint8_t invert);
static void switch_debounce(SwitchDebounce_t *d, uint8_t decoded);

/* Public Function Implementations -------------------------------------------*/

void SBUS_Init(UART_HandleTypeDef *huart) {
  sbus_huart = huart;
  sbus_last_frame_tick = HAL_GetTick();
  s1_debounce.candidate = 0U;
  s1_debounce.count = 0U;
  s1_debounce.value = 0U;
  s2_debounce = s1_debounce;
  // 启动DMA接收，数据目标是dma_rx_buf
  SBUS_Open();
}

/**
 * @brief SBUS接收中断开启
 */
void SBUS_Open() {
  if (sbus_huart == NULL) {
    return;
  }
  if (HAL_UARTEx_ReceiveToIdle_DMA(sbus_huart, dma_rx_buf, 25) != HAL_OK) {
    HAL_UART_AbortReceive(sbus_huart);
    HAL_UARTEx_ReceiveToIdle_DMA(sbus_huart, dma_rx_buf, 25);
  }
  // SBUS is decoded only after a complete frame; ignore the DMA half event.
  if (sbus_huart->hdmarx != NULL) {
    __HAL_DMA_DISABLE_IT(sbus_huart->hdmarx, DMA_IT_HT);
  }
}

/**
 * @brief 检查遥控器链路是否丢失
 * @note  在控制周期中周期调用；无符号差值天然处理 HAL_GetTick 回绕。
 * @retval 1=信号丢失，0=链路正常
 */
uint8_t SBUS_IsLinkLost(void) {
  return (uint8_t)((HAL_GetTick() - sbus_last_frame_tick) > SBUS_LINK_TIMEOUT_MS);
}

/**
 * @brief SBUS 接收中断回调处理函数
 * @note  由 HAL_UARTEx_RxEventCallback 调用 (BSP_Usart.c)。
 */
void SBUS_RX_Callback_Handler(uint16_t size) {
  if (size != 25U) {
    return;
  }
  const uint8_t footer = dma_rx_buf[24];
  const uint8_t flags = dma_rx_buf[23];
  const uint8_t footer_valid =
      (footer == 0x00U) || ((footer & 0x0FU) == 0x04U);
  // SBUS flags byte: bit 2 = frame lost, bit 3 = failsafe active.  Receivers
  // may continue emitting structurally valid frames during a short impact
  // dropout, with their configured failsafe switch positions in the channel
  // payload.  Never publish those positions as operator commands and do not
  // refresh the valid-frame timestamp; a persistent dropout is handled by the
  // SBUS_LINK_TIMEOUT_MS link-loss zeroing below.
  const uint8_t receiver_frame_invalid = (uint8_t)(flags & 0x0CU);
  if (dma_rx_buf[0] != 0x0FU || !footer_valid || receiver_frame_invalid != 0U) {
    return;
  }
  // 将DMA接收缓冲区的数据安全地复制到解码缓冲区
  memcpy(sbus_decode_buf, dma_rx_buf, 25);

  // Timestamp in the IRQ callback so task scheduling cannot create false loss.
  sbus_last_frame_tick = HAL_GetTick();
  // 设置接收完成标志
  sbus_rx_completed = 1;
}

void SBUS_Handle(void) {
  /* 链路丢失: 摇杆立刻回零, 防止偏航/俯仰目标继续按最后一帧的杆量累加;
   * 开关保持最后一次确认的档位, 绝不伪造开关动作 (否则可能误发射)。 */
  if (SBUS_IsLinkLost()) {
    sbus_rx_data.yaw = 0;
    sbus_rx_data.pitch = 0;
    sbus_rx_data.jog = 0;
    sbus_rx_data.valid = 0U;
    return;
  }

  if (!sbus_rx_completed) {
    return; // 没有新帧, 保持上一帧结果
  }
  sbus_rx_completed = 0; // 清除标志，避免重复处理

  // 对解码缓冲区sbus_decode_buf中的安全数据进行解析
  const uint8_t footer = sbus_decode_buf[24];
  if (sbus_decode_buf[0] != 0x0F ||
      (footer != 0x00U && (footer & 0x0FU) != 0x04U)) {
    return;
  }

  /* 精确的16通道解析 (ET07 只输出前 10 路, 后 6 路恒为 0, 解析出来也不用) */
  sbus_raw.ch[0] = ((sbus_decode_buf[1] | sbus_decode_buf[2] << 8) &
                    0x07FF); // J1（右手左右）
  sbus_raw.ch[1] = ((sbus_decode_buf[2] >> 3 | sbus_decode_buf[3] << 5) &
                    0x07FF); // J3（左手上下）
  sbus_raw.ch[2] = ((sbus_decode_buf[3] >> 6 | sbus_decode_buf[4] << 2 |
                     sbus_decode_buf[5] << 10) &
                    0x07FF); // J2（右手上下）
  sbus_raw.ch[3] = ((sbus_decode_buf[5] >> 1 | sbus_decode_buf[6] << 7) &
                    0x07FF); // J4（左手左右）
  sbus_raw.ch[4] =
      ((sbus_decode_buf[6] >> 4 | sbus_decode_buf[7] << 4) & 0x07FF); // SA
  sbus_raw.ch[5] = ((sbus_decode_buf[7] >> 7 | sbus_decode_buf[8] << 1 |
                     sbus_decode_buf[9] << 9) &
                    0x07FF); // SB
  sbus_raw.ch[6] =
      ((sbus_decode_buf[9] >> 2 | sbus_decode_buf[10] << 6) & 0x07FF); // SC
  sbus_raw.ch[7] = ((sbus_decode_buf[10] >> 5 | sbus_decode_buf[11] << 3) &
                    0x07FF); // SD
  sbus_raw.ch[8] =
      ((sbus_decode_buf[12] | sbus_decode_buf[13] << 8) & 0x07FF); // SE
  sbus_raw.ch[9] = ((sbus_decode_buf[13] >> 3 | sbus_decode_buf[14] << 5) &
                    0x07FF); // SF

  /* ---------------- 模拟量: 原始值 - 中值 (约 ±671), 中值附近做死区 ------- */
  sbus_rx_data.yaw = sbus_axis_to_value(sbus_raw.ch[SBUS_CH_YAW], SBUS_CH_YAW_INVERT);
  sbus_rx_data.pitch =
      sbus_axis_to_value(sbus_raw.ch[SBUS_CH_PITCH], SBUS_CH_PITCH_INVERT);
  sbus_rx_data.jog =
      sbus_axis_to_value(sbus_raw.ch[SBUS_CH_JOG], SBUS_CH_JOG_INVERT);

  /* ---------------- 开关量: 1=低端 / 2=中档 / 3=高端 ---------------- */
  switch_debounce(&s1_debounce,
                  sbus_switch_to_level(sbus_raw.ch[SBUS_CH_SW1], SBUS_SW1_INVERT));
  switch_debounce(&s2_debounce,
                  sbus_switch_to_level(sbus_raw.ch[SBUS_CH_SW2], SBUS_SW2_INVERT));
  sbus_rx_data.s1 = s1_debounce.value;
  sbus_rx_data.s2 = s2_debounce.value;

  sbus_rx_data.valid = 1U;
}

/* Private Function Implementations ------------------------------------------*/

/**
 * @brief 摇杆原始值 -> 居中值 (约 -671 ~ +671)
 * @note  只做限幅 + 去中值 + 死区, 不做任何量程缩放。缩放交给控制层的增益。
 */
static int16_t sbus_axis_to_value(uint16_t raw, uint8_t invert) {
  int32_t v;

  if (raw < SBUS_MIN_VALUE)
    raw = SBUS_MIN_VALUE;
  if (raw > SBUS_MAX_VALUE)
    raw = SBUS_MAX_VALUE;

  v = (int32_t)raw - (int32_t)SBUS_MID_VALUE;

  if (v >= -(int32_t)SBUS_STICK_DEADZONE &&
      v <= (int32_t)SBUS_STICK_DEADZONE) {
    v = 0;
  }

  if (invert) {
    v = -v;
  }
  return (int16_t)v;
}

/**
 * @brief 三档开关原始值 -> 档位
 * @note  高端默认当作 SBUS_SW_HIGH。物理方向相反时把 SBUS_SWx_INVERT 置 1。
 */
static uint8_t sbus_switch_to_level(uint16_t raw, uint8_t invert) {
  uint8_t level;

  if (raw < SBUS_MIN_VALUE)
    raw = SBUS_MIN_VALUE;
  if (raw > SBUS_MAX_VALUE)
    raw = SBUS_MAX_VALUE;

  if (raw >= (uint16_t)(SBUS_MID_VALUE + SBUS_SWITCH_BAND)) {
    level = SBUS_SW_HIGH;
  } else if (raw <= (uint16_t)(SBUS_MID_VALUE - SBUS_SWITCH_BAND)) {
    level = SBUS_SW_LOW;
  } else {
    level = SBUS_SW_MID;
  }

  if (invert) {
    if (level == SBUS_SW_HIGH) {
      level = SBUS_SW_LOW;
    } else if (level == SBUS_SW_LOW) {
      level = SBUS_SW_HIGH;
    }
  }
  return level;
}

/**
 * @brief 开关量两帧确认, 防止单帧干扰触发发射
 * @note  连续 SWITCH_CONFIRM_FRAMES 帧解码一致才发布。
 *        三档开关本就用区间判档, 不会产生 "档位之间" 的无效值,
 *        所以这里不需要额外的无效值处理。上电初值为 0 (=未确认)。
 */
static void switch_debounce(SwitchDebounce_t *d, uint8_t decoded) {
  if (decoded == d->value) {
    d->candidate = 0U;
    d->count = 0U;
    return;
  }
  if (d->candidate == decoded) {
    if (d->count < SWITCH_CONFIRM_FRAMES) {
      d->count++;
    }
  } else {
    d->candidate = decoded;
    d->count = 1U;
  }
  if (d->count >= SWITCH_CONFIRM_FRAMES) {
    d->value = decoded;
    d->candidate = 0U;
    d->count = 0U;
  }
}
