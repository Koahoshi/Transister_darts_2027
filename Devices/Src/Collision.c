/**
 * @file Collision.c
 * @brief 碰撞开关驱动 —— 只维护撞板标志
 */
#include "Collision.h"

uint8_t Collision_Flag[COLLISION_NUM];

static const uint16_t Collision_Pin[COLLISION_NUM] =
{
    COLLISION_LEFT_PIN,
    COLLISION_RIGHT_PIN,
};

static uint8_t Collision_DebCnt[COLLISION_NUM];

void Collision_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* 上拉输入: 模块插好时自己驱动 OUT; 上拉只为断线/没插时不悬空(读到高 = 无碰撞) */
    gpio.Pin  = COLLISION_LEFT_PIN | COLLISION_RIGHT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(COLLISION_PORT, &gpio);
}

void Collision_Handle(void)
{
    for (uint8_t i = 0; i < COLLISION_NUM; i++)
    {
        /* 低电平 = 撞上。连续 COLLISION_DEBOUNCE_CNT 帧一致才改标志 */
        uint8_t hit = (HAL_GPIO_ReadPin(COLLISION_PORT, Collision_Pin[i]) == GPIO_PIN_RESET) ? 1 : 0;

        if (hit == Collision_Flag[i])
        {
            Collision_DebCnt[i] = 0;                    /* 电平没变, 计数清零 */
        }
        else if (++Collision_DebCnt[i] >= COLLISION_DEBOUNCE_CNT)
        {
            Collision_DebCnt[i] = 0;
            Collision_Flag[i]   = hit;                  /* 连续 N 帧一致, 认可翻转 */
        }
    }
}
