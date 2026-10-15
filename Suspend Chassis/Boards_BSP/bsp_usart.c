/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_usart.h"
#include "usart.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
/* 装配层实例：遥控器解码输出、串口接收缓冲区与图传工作区 */
Remote_Pack_t  Remote_Pack;
uint8_t        DR16_Buffer[DR16_RX_LEN];
VT13_Rx_Struct VT13_rxdata;
uint8_t        VT13_Buffer[VT13_RX_LEN];

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		串口初始化, 开启串口接收
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  直接用HAL库函数，旧代码是自己写了一个开启中断
*/
void BSP_USART_Init(void)
{
	HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
//	HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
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
		if( huart == &DR16_HUART)
		{
		    DR16_Conversion(DR16_Buffer,&Remote_Pack);
			HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
	    }
//		else if(huart == &VT13_HUART)
//		{
//			VT13_Conversion(VT13_Buffer, &VT13_rxdata, VT13_RX_LEN, &Remote_Pack);
//			HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
//		}
		//	else if(huart==&huart)
		//  …………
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
	//再次开启对应串口接收数据
	if(huart == &DR16_HUART)
	{
	    HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
	}
//	else if(huart == &VT13_HUART)
//	{
//	    HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
//	}
	//	else if(huart==&huart)
	//  …………
}

/**
* @brief			串口通信发送数据初始化
  * @param[out]		none
  * @param[in]
  * @retval
*/
void USART_Init_DMA_tx(UART_HandleTypeDef *huart,DMA_HandleTypeDef *hdma_usart_tx)
{
	__HAL_UART_ENABLE(huart);

	//使能DMA串口发送
	SET_BIT(huart->Instance->CR3, USART_CR3_DMAT);

    //失效DMA
    __HAL_DMA_DISABLE(hdma_usart_tx);

	//等待失效完成
    while(hdma_usart_tx->Instance->CR & DMA_SxCR_EN)
    {
		__HAL_DMA_DISABLE(hdma_usart_tx);
    }

	if(huart->Instance ==USART2)
    hdma_usart_tx->Instance->PAR = (uint32_t) & (USART2->DR);

    //使能DMA传输完成中断
    __HAL_DMA_ENABLE_IT(hdma_usart_tx,DMA_IT_TC);
}

/**
  * @brief		串口发送
  * @param[out]
  * @param[in]
  * @retval
  * @attention  相应的串口dma要去usart.h中手动声明
*/
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart,DMA_HandleTypeDef *hdma_usart_tx,uint8_t *buffer, uint32_t size)
{
	if(huart->Instance ==USART2)
	HAL_DMA_Start_IT(hdma_usart_tx,(uint32_t)buffer,(uint32_t)&(USART2->DR),size);
}
