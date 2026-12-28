/**
 ******************************************************************************
 * @file    hal_compat.h
 * @brief   主机侧最小 HAL 替身：只提供 APP 层真正用到的类型与函数
 ******************************************************************************
 * @note    为什么不直接编 CubeMX 的 Drivers/：
 *          它需要完整的 CMSIS + HAL 源码树和正确的编译器宏（-mcpu 等），
 *          在 x86 上编不过；而且 APP 层其实只用到两样东西——
 *          "CAN/UART 句柄变量"和"HAL_GetTick()"。
 *
 *          于是 tests/stub/ 里用同名头文件（main.h / usart.h / can.h /
 *          usbd_cdc_if.h）把 CubeMX 的入口挡住，内容只有这些类型定义。
 *          因为 Makefile 的 include 路径里**没有** Core/Inc、Drivers/、Middlewares/，
 *          `#include "main.h"` 会自然落到这里的替身上，源码一行都不用改。
 *
 *          这样测的就是真实的 APP 层代码，HAL 只是个变量壳子。
 ******************************************************************************
 */
#ifndef HEAVY_TEST_HAL_COMPAT_H
#define HEAVY_TEST_HAL_COMPAT_H

#include <stdint.h>

/* CubeMX 里这两个都是带一堆成员的大结构体，APP 层只把 &hcanX 当不透明指针往下传，
 * 所以给个空壳就够（RM_Bus_Send 的实现也只用 handle 判等）。 */
typedef struct
{
    uint32_t Instance;
} CAN_HandleTypeDef;

typedef struct
{
    uint32_t Instance;
    uint32_t RxEventType;
    uint32_t ErrorCode;
    uint8_t *pRxBuffPtr;
    uint16_t RxXferSize;
} UART_HandleTypeDef;

#define HAL_UART_RXEVENT_TC   0U
#define HAL_UART_RXEVENT_IDLE 2U

/* 只有 communication.c 会看返回值以外的部分：它用 DMA 发视觉帧，
 * 主机侧不需要真发，给个成功就好（帧内容从 minipc_tx 直接读）。 */
typedef enum
{
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern CAN_HandleTypeDef hcan3;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart6;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart8;

/** @brief HAL 时基。由测试通过 stub_tick_set()/stub_tick_advance() 驱动 */
uint32_t HAL_GetTick(void);

/* 记录 DMA 接收缓冲区，由测试填入字节后调用真实的 BSP 回调。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);

/** @brief 串口 DMA 发送替身：只计数，不真发 */
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);

#endif /* HEAVY_TEST_HAL_COMPAT_H */
