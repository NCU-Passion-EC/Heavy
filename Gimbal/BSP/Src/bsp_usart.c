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
#include "communication.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
/* 装配层实例：遥控器解码输出、串口接收缓冲区与图传工作区 */
Remote_Pack_t  Remote_Pack;
uint8_t        DR16_Buffer[DR16_RX_LEN];
VT13_Rx_Struct VT13_rxdata;
//图传串口是字节流多路复用：0xA9 0x53 遥控帧(21B) 与 0xA5 裁判系统帧(变长，0x0311 整帧 69B、
//0x0310 整帧 309B)混在一起传。缓冲必须是"最长一帧 + 余量"，不能拿 VT13_RX_LEN(21) 当长度，
//否则 DMA 会在 21 字节处把 0x0311 从中间截断，解包层再正确也拼不回来。
uint8_t        VT13_Buffer[VT13_RX_BUF_LEN];
volatile uint32_t Remote_Update_Time;   //最近一次收到遥控数据的时间，用于断联检测
volatile uint32_t Remote_Rx_Err_Cnt;    //DR16长度异常帧计数(调试用)
static   uint32_t VT13_Rc_Frame_Cnt;    //VT13 累计解出的有效遥控帧数(调试用，可看出链路是否只来了0x0311)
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
	HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_BUF_LEN);

	 //miniPC
	HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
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
		   //DBUS帧没有校验，长度不符说明这一帧不完整，直接丢弃；
		   //否则半帧会被当成整帧解码，把上一帧的残留字节写进通道值，云台会瞬间跳一下
		   //长度对了也不一定是真帧：用 VT13 时 DBUS 口悬空，噪声也能凑出 18 字节，
		   //还要过一遍量程判断（四通道在 364~1684 附近、s1/s2 只可能是 1/2/3）
		   if((Size == DR16_RX_LEN) && DR16_Frame_Is_Valid(DR16_Buffer))
		   {
		       DR16_Conversion(DR16_Buffer,&Remote_Pack);
		       Remote_Update_Time = HAL_GetTick();   //记录最近一次收到遥控数据的时间
		   }
		   else
		   {
		       Remote_Rx_Err_Cnt++;   //调试用：长度异常/噪声帧计数，正常应保持为0
		   }
		   HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART,DR16_Buffer,DR16_RX_LEN);
	    }
		else if(huart == &MINIPC_HUART)//minipc
		{
			Gimbal_MiniPC_Data_Get(Minipc_Rx_Buffer);
			HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
		}
	    else if(huart == &VT13_HUART)//图传链路，新遥控器 + 自定义终端
		{
			//Size 是本次空闲中断前 DMA 实际收到的字节数，必须传它。
			//以前传常量 VT13_RX_LEN(21)，无论实际来多少都只解 21 字节，
			//0x0311 整帧 69 字节只能被解到 1/3，后面的帧全部错位。
			uint8_t rc_frames = VT13_Conversion(VT13_Buffer, &VT13_rxdata, Size, &Remote_Pack);

			//只有真解出过遥控帧才算"遥控器在线"。
			//链路上 0x0311(自定义终端)是另一路输入，它不断刷新会让断联保护和
			//输入衰减系数全都失效 —— 遥控器已经掉线，云台却还在按最后一帧跑。
			if(rc_frames > 0U)
			{
				VT13_Rc_Frame_Cnt += rc_frames;
				Remote_Update_Time = HAL_GetTick();
			}
			HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_BUF_LEN);//再次开启对应串口接收数据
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
	else if(huart == &MINIPC_HUART)//minipc
	{ 
		HAL_UARTEx_ReceiveToIdle_DMA(&MINIPC_HUART,Minipc_Rx_Buffer,MINIPC_RX_LEN);
	}
    else if(huart == &VT13_HUART)//图传链路，新遥控器
	{ 		
		HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART,VT13_Buffer,VT13_RX_BUF_LEN);//再次开启对应串口接收数据
    }  
		
	//	else if(huart==&huart)
	//  …………	
}









