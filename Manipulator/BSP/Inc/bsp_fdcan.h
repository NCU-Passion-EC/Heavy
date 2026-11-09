#ifndef __BSP_FDCAN_H
#define __BSP_FDCAN_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "fdcan.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern FDCAN_RxHeaderTypeDef  FDCAN1_Rx_Header;
extern FDCAN_RxHeaderTypeDef  FDCAN2_Rx_Header;
extern FDCAN_RxHeaderTypeDef  FDCAN3_Rx_Header;
extern uint8_t FDCAN1_RX_Data[8];
extern uint8_t FDCAN2_RX_Data[8];
extern uint8_t FDCAN3_RX_Data[8];

/* FDCAN运行态计数，供调试器观察：正常运行时 Drop/Fail 不增长、Init_Err_Flags 为0 */
extern volatile uint32_t FDCAN_Tx_Drop_Cnt;       //发送被拒收的帧数(参数非法/未启动/Tx FIFO满)
extern volatile uint32_t FDCAN_Tx_Fail_Cnt;       //HAL_FDCAN_AddMessageToTxFifoQ 失败次数
extern volatile uint32_t FDCAN_Tx_Sent_Cnt;       //成功写入硬件Tx FIFO的帧数
extern volatile uint32_t FDCAN_Rx_Cnt;            //成功取出的接收帧数
extern volatile uint32_t FDCAN_Init_Err_Flags;    //BSP_FDCAN_Init 失败位标志

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_FDCAN_Init(void);    

#endif
