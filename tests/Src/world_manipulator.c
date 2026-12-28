/**
 ******************************************************************************
 * @file    world_manipulator.c
 * @brief   Manipulator 测试的外部世界：串口接收事件 + 任务推进
 ******************************************************************************
 * @note    只替代 HAL 和时钟，手柄解包、更新时间与衰减均走固件实现。
 ******************************************************************************
 */
#include <string.h>

#include "hal_compat.h"
#include "stub_hal.h"
#include "bsp_usart.h"
#include "esp32_receive.h"
#include "mode_manager.h"
#include "motor_config.h"
#include "test.h"
#include "world_manipulator.h"

static uint32_t s_tick_base;

void world_manipulator_reset(void)
{
    memset(&Remote_Pack, 0, sizeof(Remote_Pack));
    memset(&Esp32_Pack, 0, sizeof(Esp32_Pack));

    stub_tick_set(1000U);
    s_tick_base = stub_tick_now();
    Remote_Update_Time = 0U;
    BSP_USART_Init();
    Remote_Input_Scale_Update();
    world_manipulator_drain();
}

void world_manipulator_drain(void)
{
    /* 解析器里的静态计数器跨用例累计，清零以便断言"这一批解出几帧" */
    Esp32_Rx_Frame_Cnt = 0U;
    Esp32_Rx_Err_Cnt   = 0U;
}

static void feed_uart(UART_HandleTypeDef *uart, const uint8_t *buf, uint16_t len)
{
    if (uart->pRxBuffPtr == NULL || len > uart->RxXferSize) {
        CHECK(uart->pRxBuffPtr != NULL);
        CHECK(len <= uart->RxXferSize);
        return;
    }
    memcpy(uart->pRxBuffPtr, buf, len);
    uart->RxEventType = len == uart->RxXferSize ? HAL_UART_RXEVENT_TC : HAL_UART_RXEVENT_IDLE;
    uart->pRxBuffPtr = NULL;  /* 回调必须重挂 DMA，下次注入才能收到数据 */
    HAL_UARTEx_RxEventCallback(uart, len);
}

void world_manipulator_feed(const uint8_t *buf, uint16_t len)
{
    feed_uart(&ESP32_SBUS_HUART, buf, len);
}

void world_manipulator_feed_vt13(const uint8_t *buf, uint16_t len)
{
    feed_uart(&ESP32_CUSTOM_HUART, buf, len);
}

void world_manipulator_run(unsigned cycles)
{
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        Mode_Manager();
    }
}

void world_manipulator_control_init(void)
{
    Motor_Config_Init();
}

void world_manipulator_run_control(unsigned cycles)
{
    /* 按固定顺序推进控制与模式任务，每周期 2ms。 */
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        Motor_Config_Update();
        Mode_Manager();
    }
}

void world_manipulator_run_ms(uint32_t ms)
{
    world_manipulator_run(ms / 2U);
}

uint32_t world_manipulator_tick(void)
{
    return stub_tick_now() - s_tick_base;
}
