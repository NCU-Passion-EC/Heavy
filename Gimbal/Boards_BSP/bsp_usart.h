#ifndef __BSP_USART_H
#define __BSP_USART_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "remote_data.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DR16_HUART  huart3
/* 启用图传链路新遥控器时, 再按实际接线打开并修改下面这一行 */
#define VT13_HUART  huart1
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Remote_Pack_t  Remote_Pack;
extern uint8_t        DR16_Buffer[DR16_RX_LEN];
extern VT13_Rx_Struct VT13_rxdata;
extern uint8_t        VT13_Buffer[VT13_RX_LEN];
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_USART_Init(void);
#endif
