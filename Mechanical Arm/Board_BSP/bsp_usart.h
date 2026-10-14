#ifndef __BSP_USART_H
#define __BSP_USART_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_USART_Init(void);
void USART_Init_DMA_tx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx);
void USART_Init_DMA_rx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_rx, uint8_t *rx_buf, uint8_t rx_buf_size);
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx, uint8_t *buffer, uint32_t size);

#endif
