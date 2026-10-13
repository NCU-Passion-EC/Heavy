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
#include "remote_control.h"
#include "auto_aim.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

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
	HAL_UARTEx_ReceiveToIdle_DMA(&REMOTE_HUART,Remote_Buffer,REMOTE_RX_LEN);
	HAL_UARTEx_ReceiveToIdle_DMA(&VIDEO_TRANSMISSION_HUART,Video_Transmission_Buffer,VIDEO_TRANSMISSION_RX_BUFFER_SIZE);

	 //miniPC
	HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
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
		if(huart == &REMOTE_HUART )//DBUS,旧遥控
		{ 
		   Remote_Conversion(Remote_Buffer,&Remote_Pack);
		   HAL_UARTEx_ReceiveToIdle_DMA(&REMOTE_HUART,Remote_Buffer,REMOTE_RX_LEN);
	    }  
		else if(huart == &MINIPC_HUART)//minipc
		{ 
			Gimbal_MiniPC_Data_Get(Minipc_Rx_Buffer);
			HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
		}
	    else if(huart == &VIDEO_TRANSMISSION_HUART)//图传链路，新遥控器
		{ 		
			Video_Transmission_Conversion( Video_Transmission_Buffer, &Video_Transmission_Rx,Size);
			HAL_UARTEx_ReceiveToIdle_DMA(&VIDEO_TRANSMISSION_HUART,Video_Transmission_Buffer,VIDEO_TRANSMISSION_RX_BUFFER_SIZE);//再次开启对应串口接收数据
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
	if(huart == &REMOTE_HUART)//旧遥控
	{ 		
	    HAL_UARTEx_ReceiveToIdle_DMA(&REMOTE_HUART,Remote_Buffer,REMOTE_RX_LEN);;//再次开启对应串口接收数据
	}  
	else if(huart == &MINIPC_HUART)//minipc
	{ 
		HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
	}
    else if(huart == &VIDEO_TRANSMISSION_HUART)//图传链路，新遥控器
	{ 		
		HAL_UARTEx_ReceiveToIdle_DMA(&VIDEO_TRANSMISSION_HUART,Video_Transmission_Buffer,VIDEO_TRANSMISSION_RX_BUFFER_SIZE);//再次开启对应串口接收数据
    }  
		
	//	else if(huart==&huart)
	//  …………	
}









