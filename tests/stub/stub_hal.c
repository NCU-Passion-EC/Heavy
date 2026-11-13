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

UART_HandleTypeDef huart1 = { 1U };
UART_HandleTypeDef huart2 = { 2U };
UART_HandleTypeDef huart3 = { 3U };
UART_HandleTypeDef huart6 = { 6U };
UART_HandleTypeDef huart8 = { 8U };

static uint32_t s_tick;

uint32_t HAL_GetTick(void)
{
    return s_tick;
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
