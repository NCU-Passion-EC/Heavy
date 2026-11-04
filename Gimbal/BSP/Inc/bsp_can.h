#ifndef __BSP_CAN_H
#define __BSP_CAN_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "can.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的变量声明 -----------------------------------------------*/
/* CAN运行态计数，供调试器观察：正常运行时 Drop/Fail 应保持不增长、Init_Err_Flags 应为0 */
extern volatile uint32_t CAN_Tx_Drop_Cnt;       //队列满被拒收的帧数
extern volatile uint32_t CAN_Tx_Fail_Cnt;       //HAL_CAN_AddTxMessage 失败次数
extern volatile uint32_t CAN_Tx_Sent_Cnt;       //成功填入硬件邮箱的帧数
extern volatile uint32_t CAN_Tx_Complete_Cnt;   //发送完成回调次数
extern volatile uint32_t CAN_Init_Err_Flags;    //BSP_CAN_Init 失败位标志

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_CAN_Init(void);    
void BSP_CAN_Tx_Process(void);

#endif
