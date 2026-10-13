/*******************************************************************************
  文 件 名   : bsp_usart.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.1.21
  最近修改   : 
  功能描述   : 
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_usart.h"
#include "remote_data.h"
#include "custom_data.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
uint8_t Arm_Tx_Busy;

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		串口初始化
  * @param[out]	none
  * @param[in]	none
  * @retval		none	
  * @attention  其实就是开启串口接收而已，没啥特别的，甚至不要这个函数，记得自己开启串口接收也行。
*/
void BSP_USART_Init(void)
{
	Arm_Tx_Busy = 0;                                              // 发送忙标志清零
	HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_LEN);
	HAL_UARTEx_ReceiveToIdle_DMA(&CUSTOM_HUART,Custom_Buffer,CUSTOM_RX_LEN);
	
}

/**
  * @brief		串口接收事件回调函数
  * @param[out]	串口句柄：        huart
  * @param[in]	接收到的字节数：  Size
  * @retval		none	
  * @attention  所有的串口接收空闲中断，都在这里集中处理
*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)    
{ 
	if(huart->RxEventType == HAL_UART_RXEVENT_IDLE || huart->RxEventType == HAL_UART_RXEVENT_TC)//防止DMA接收过半事件的干扰
	{
		if(huart == &DR16_HUART )
		{ 
		   DR16_Conversion(DR16_Buffer, &Remote_Pack);
		   HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	    }
		else if(huart == &VT13_HUART)
		{
			VT13_Conversion(VT13_Buffer, &VT13_rxdata,VT13_RX_LEN);
			HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_LEN);
		}
		else if(huart == &CUSTOM_HUART )
		{ 
		   Custom_Conversion(&Custom_Pack, Custom_Buffer);
		   HAL_UARTEx_ReceiveToIdle_DMA(&CUSTOM_HUART,Custom_Buffer,CUSTOM_RX_LEN);
	    }
		//	else if(huart==&huart)
		//  …………	
	//}
	}
}
/**
  * @brief		串口错误中断回调函数
  * @param[out]	串口句柄  huart
  * @param[in]	none
  * @retval		none	
  * @attention  这里的串口错误中断回调函数是为了应对：串口接收数据过程中出现错误（比如接口接触不良，波特率异常，有设备
  在传输数据中突然掉线等）时，防止串口在一轮接收结束后，串口空闲中断与DMA均被关闭，而使得两者无法通过在回调函数中的
  HAL_UARTEx_ReceiveToIdle_DMA()来重启（这就导致发生错误时，就无法无法接收后续的新数据）所以若发生了错误我们需要在
  HAL_UART_ErrorCallback()中再重新开启接收，不然错误一旦发生，串口就再也不会继续接收数据了。
*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart == &DR16_HUART )
	{ 
	   HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	}
	else if(huart == &VT13_HUART)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_LEN);
	}
	else if(huart == &CUSTOM_HUART )
	{ 
	   Arm_Tx_Busy = 0;
	   HAL_UARTEx_ReceiveToIdle_DMA(&CUSTOM_HUART,Custom_Buffer,CUSTOM_RX_LEN);
	}
	//	else if(huart==&huart)
	//  …………	
}

/**
  * @brief		串口发送完成回调函数
  * @param[out]	串口句柄：huart
  * @param[in]	none
  * @retval		none
  * @attention  DMA 发送完成后会进入这里，表示一帧数据已经搬完
  *             注意：DMA 搬完不代表 UART 最后一个字节已经发完，
  *             但用 HAL_UART_Transmit_DMA 时 HAL 已经帮你等了 TC
*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
//	if(huart == &ARM_HUART)
//	{
//		Arm_Tx_Busy = 0;          // 清除发送忙标志，允许发下一帧
//		// 如果需要连续发送，可以在这里启动下一帧：
//		// HAL_UART_Transmit_DMA(&ARM_HUART, Arm_Tx_Buffer, len);
//	}
	//	else if(huart==&huart)
	//  …………
}

/**
  * @brief		串口 DMA 发送数据
  * @param[out]	串口句柄：      huart
  * @param[in]	待发送缓冲区：  buffer
  * @param[in]	发送长度：      size
  * @retval		none
  * @attention  发送前会判断忙标志，忙则直接丢弃本次发送
*/
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, uint8_t *buffer, uint32_t size)
{
//	if(huart == &ARM_HUART)
//	{
//		if(Arm_Tx_Busy) return;              // 上一次还没发完，丢弃
//		if(size == 0)   return;

//		Arm_Tx_Busy = 1;
//		if(HAL_UART_Transmit_DMA(huart, buffer, size) != HAL_OK)
//		{
//			Arm_Tx_Busy = 0;                 // 启动失败，清标志
//		}
//	}
	//	else if(huart==&huart)
	//  …………
}

