/*******************************************************************************
  文 件 名   : bsp_usart.c
  版 本 号   : V1.0
  生成日期   : 2026.11.5
  最近修改   :
  功能描述   : ESP32 转发器串口接收（USART1 + DMA + 空闲中断）
  函数列表   : BSP_USART_Init/
               HAL_UARTEx_RxEventCallback / HAL_UART_ErrorCallback
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_usart.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
uint8_t  ESP32_SBUS_Buffer[ESP32_SBUS_RX_LEN] __attribute__((section(".AXI_SRAM")));
volatile uint32_t ESP32_Uart_Err_Code;      //串口错误累积，正常为0

// 下面这部分是模拟从图传链路接收自定义控制器消息的
uint8_t ESP32_Custom_Buffer[VT13_RX_BUF_LEN] __attribute__((section(".AXI_SRAM")));
VT13_Rx_Struct  VT13_rxdata;
static uint32_t VT13_Rc_Frame_Cnt;           	//VT13 累计解出的有效遥控帧数(调试用，可看出链路是否只来了0x0311)
volatile uint32_t Remote_Update_Time;   		//最近一次收到遥控数据的时间，用于断联检测
volatile uint32_t Remote_Rx_Err_Cnt;    		//DR16长度异常帧计数(调试用)
static float      Remote_Input_Scale = 1.0f;   //遥控输入衰减系数，断流时从1.0衰减到0
Remote_Pack_t Remote_Pack;   					//遥控器解包结果

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief        开启串口接收
  * @param[in]    none
  * @retval        none
  * @attention    DMA 用 NORMAL 模式，每次空闲中断后重挂；接收长度就是整帧长度，
  *             所以缓冲里永远是"一帧起头"的字节，不需要拼残帧。
*/
void BSP_USART_Init(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_SBUS_HUART, ESP32_SBUS_Buffer, ESP32_SBUS_RX_LEN);
    HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_CUSTOM_HUART, ESP32_Custom_Buffer, VT13_RX_BUF_LEN);
}

/**
  * @brief        串口接收事件回调（空闲 / 传输完成）
  * @param[in]    huart：串口句柄，Size：本次实际收到的字节数
  * @retval        none
  * @attention    1) 只处理 IDLE 和 TC，过滤掉 DMA 半传输事件；
  *             2) 解出帧才刷新在线时刻：否则噪声也能让断联保护失效；
  *             3) 无论解没解开都要重挂，否则下一次数据来了没人收。
*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->RxEventType == HAL_UART_RXEVENT_IDLE || huart->RxEventType == HAL_UART_RXEVENT_TC)//防止DMA接收过半事件的干扰
	{
		if(huart == &ESP32_SBUS_HUART)
		{
		   if((Size == ESP32_SBUS_RX_LEN))
		   {
		       Esp32_Conversion(ESP32_SBUS_Buffer, Size, &Esp32_Pack);
		       Remote_Update_Time = HAL_GetTick();   //记录最近一次收到遥控数据的时间
		   }
		   else Remote_Rx_Err_Cnt++;   //调试用：长度异常/噪声帧计数，正常应保持为0
		   HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_SBUS_HUART,ESP32_SBUS_Buffer,ESP32_SBUS_RX_LEN);
	    }
	    else if(huart == &ESP32_CUSTOM_HUART)// 走ESP32链路的自定义控制器，平时调试用，协议格式和VT13一样
		{
			uint8_t rc_frames = VT13_Conversion(ESP32_Custom_Buffer, &VT13_rxdata, Size, &Remote_Pack);
			if(rc_frames > 0U)
			{
				VT13_Rc_Frame_Cnt += rc_frames;
				Remote_Update_Time = HAL_GetTick();
			}
			HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_CUSTOM_HUART,ESP32_Custom_Buffer,VT13_RX_BUF_LEN);//再次开启对应串口接收数据
		}
		//	else if(huart==&huart)
		//  …………	
	//}
	}
}

/**
  * @brief        串口错误中断回调
  * @param[in]    huart：串口句柄
  * @retval        none
  * @attention    DMA 接收下 HAL 把任何串口错误都当阻塞错误：UART_EndRxTransfer +
  *             中止 DMA，且不会自动恢复。所以这里必须重新开启接收，
  *             否则出错一次就再也收不到数据。
*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart == &ESP32_SBUS_HUART)
    {
        ESP32_Uart_Err_Code |= huart->ErrorCode;
        HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_SBUS_HUART, ESP32_SBUS_Buffer, ESP32_SBUS_RX_LEN);
    }
	else if(huart == &ESP32_CUSTOM_HUART)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&ESP32_CUSTOM_HUART,ESP32_Custom_Buffer,VT13_RX_BUF_LEN);//再次开启对应串口接收数据
	}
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
	{
		Remote_Input_Scale = 0.0f;
	}
}

float Remote_Input_Get_Scale(void)
{
	return Remote_Input_Scale;
}
