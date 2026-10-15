#ifndef __BSP_USART_H
#define __BSP_USART_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
#include "remote_data.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
/* 串口句柄映射：遥控器与图传链路分别使用哪个串口, 按板级接线配置 */
#define DR16_HUART  huart5
#define VT13_HUART  huart6

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
/* 装配层实例：遥控器解码输出、串口接收缓冲区与图传工作区 */
extern Remote_Pack_t  Remote_Pack;
extern uint8_t        DR16_Buffer[DR16_RX_LEN];
extern VT13_Rx_Struct VT13_rxdata;
extern uint8_t        VT13_Buffer[VT13_RX_LEN];

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_USART_Init(void);
void USART_Init_DMA_tx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx);
void USART_Init_DMA_rx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_rx, uint8_t *rx_buf, uint8_t rx_buf_size);
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx, uint8_t *buffer, uint32_t size);

#endif
