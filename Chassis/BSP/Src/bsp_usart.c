/*******************************************************************************
  文 件 名   : bsp_usart.c
  版 本 号   : 
  作    者   : 
  生成日期   : 
  最近修改   : 
  功能描述   : 
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_usart.h"
#include "communication.h"		//裁判系统数据入口、板间通信数据入口

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
/* 装配层实例：遥控器解码输出、串口接收缓冲区与图传工作区 */
Remote_Pack_t  Remote_Pack;
uint8_t        DR16_Buffer[DR16_RX_LEN];
/* 裁判系统接收缓冲：变长帧，按最长帧(309B)留余量开，一次空闲中断里可能含着好几帧 */
uint8_t        Referee_Buffer[REFEREE_RX_BUF_LEN];
volatile uint32_t Remote_Update_Time;   //最近一次收到遥控数据的时间，用于断联检测
volatile uint32_t Remote_Rx_Err_Cnt;    //DR16长度异常帧计数(调试用)
static   float    Remote_Input_Scale = 1.0f;   //遥控输入衰减系数，断流时从1.0衰减到0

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
	Chassis_Comm_Init();		//裁判系统解析上下文初始化，必须在开接收之前

	HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_HUART,Referee_Buffer,REFEREE_RX_BUF_LEN);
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
		if(huart == &DR16_HUART )//DBUS,旧遥控
		{
			// 长度+合理性校验，防止引脚悬空的噪声电平干扰
		   	if((Size == DR16_RX_LEN) && DR16_Frame_Is_Valid(DR16_Buffer))
		   	{
		       DR16_Conversion(DR16_Buffer,&Remote_Pack);
		       Remote_Update_Time = HAL_GetTick();   //记录最近一次收到遥控数据的时间
		   	}
		   	else Remote_Rx_Err_Cnt++;   //调试用：长度异常/噪声帧计数，正常应保持为0
		   	HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	    }
		else if(huart == &REFEREE_HUART)//裁判系统，UART7
		{
			/* 不在这里判长度、不在这里校验：拼帧和 CRC8/CRC16 全在公共仓解析器里做，
			   半帧、粘帧、坏帧它自己处理，这里只管把收到的原始字节喂进去 */
			Chassis_Referee_Data_Update(Referee_Buffer, Size);
			HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_HUART,Referee_Buffer,REFEREE_RX_BUF_LEN);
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
	if(huart == &DR16_HUART)//旧遥控
	{ 		
	    HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);;//再次开启对应串口接收数据
	}  
	else if(huart == &REFEREE_HUART)//裁判系统
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_HUART,Referee_Buffer,REFEREE_RX_BUF_LEN);
	}
	//	else if(huart==&huart)
	//  …………	
}

/**
  * @brief		遥控输入衰减系数更新
  * @param[out]	none
  * @param[in]	none
  * @retval		none	
  * @attention  1) 在遥控数据新鲜时系数恒为1.0，对正常操作无影响；
                2) 超过 REMOTE_INPUT_HOLD_MS 没收到新帧，说明链路出现断流(实测200~240ms)，
                   此时遥控量停在最后一帧，若继续参与累加会让云台按最后的速度一直跑，
                   恢复后表现为"跑过头再顿一下"。这里让系数每周期衰减，约40ms归零，
                   云台平滑停住，而不是等500ms彻底断联才停。
                3) 只影响"连续量"(摇杆、鼠标)，按键类不参与，模式不会被误切。
*/
void Remote_Input_Scale_Update(void)
{
	if((HAL_GetTick() - Remote_Update_Time) < REMOTE_INPUT_HOLD_MS)
	{
		Remote_Input_Scale = 1.0f;
		return;
	}
	Remote_Input_Scale -= REMOTE_INPUT_DECAY_STEP;
	if(Remote_Input_Scale < 0.0f)
		Remote_Input_Scale = 0.0f;
}

float Remote_Input_Get_Scale(void)
{
	return Remote_Input_Scale;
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

	//	else if(huart==&huart)
	//  …………
}

/**
  * @brief		查询串口 DMA 发送忙标志
  * @param[in]	none
  * @retval		1：上一帧还没发完；0：可以发下一帧
  * @attention  打包前先查这个，避免改写正在被 DMA 搬走的发送缓冲区
*/
uint8_t DMA_USART_Tx_Is_Busy(void)
{
    return 0;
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
	// if(huart == &ARM_HUART)
	// {
	// 	if(Mani_Tx_Busy) return;              // 上一次还没发完，丢弃
	// 	if(size == 0)   return;

	// 	Mani_Tx_Busy = 1;
	// 	if(HAL_UART_Transmit_DMA(huart, buffer, size) != HAL_OK)
	// 	{
	// 		Mani_Tx_Busy = 0;                 // 启动失败，清标志
	// 	}
	// }
	//	else if(huart==&huart)
	//  …………
}

