/**
 ******************************************************************************
 * @file    stub_hal.c
 * @brief   句柄实例 + 可控时基
 ******************************************************************************
 * @note    时基由测试自己推进，不用真实时间：
 *          这样"遥控断联 500ms""堵转 1s""单发间隔 200ms"这类用例
 *          可以瞬间跑完几千个周期，而且结果与机器快慢无关。
 ******************************************************************************
 */
#include "hal_compat.h"
#include "stub_hal.h"

CAN_HandleTypeDef hcan1 = { 1U };
CAN_HandleTypeDef hcan2 = { 2U };
CAN_HandleTypeDef hcan3 = { 3U };

UART_HandleTypeDef huart1 = { .Instance = 1U };
UART_HandleTypeDef huart2 = { .Instance = 2U };
UART_HandleTypeDef huart3 = { .Instance = 3U };
UART_HandleTypeDef huart5 = { .Instance = 5U };
UART_HandleTypeDef huart6 = { .Instance = 6U };
UART_HandleTypeDef huart7 = { .Instance = 7U };
UART_HandleTypeDef huart8 = { .Instance = 8U };

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size)
{
    huart->pRxBuffPtr = data;
    huart->RxXferSize = size;
    return HAL_OK;
}

static uint32_t s_tick;

uint32_t HAL_GetTick(void)
{
    return s_tick;
}

/* 视觉串口发送：主机侧不真发，只记下最后一次的长度，方便断言"有没有在发"。
 * 帧内容直接读 minipc_tx 即可，不需要在这里留副本。 */
static uint16_t s_uart_tx_len;

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    (void)huart;
    (void)pData;
    s_uart_tx_len = Size;
    return HAL_OK;
}

uint16_t stub_uart_tx_len(void)
{
    return s_uart_tx_len;
}

void stub_uart_tx_reset(void)
{
    s_uart_tx_len = 0U;
}

void stub_tick_set(uint32_t ms)
{
    s_tick = ms;
}

void stub_tick_advance(uint32_t ms)
{
    s_tick += ms;
}

uint32_t stub_tick_now(void)
{
    return s_tick;
}
