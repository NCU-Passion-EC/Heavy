/*******************************************************************************
  文 件 名   : auto_aim.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.10.20
  最近修改   : 
  功能描述   : 解包与发包
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "auto_aim.h"
#include "usart.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Minipc_Tx_Struct minipc_tx; //发送给minipc的数据
Minipc_Rx_Struct minipc_rx; //接收来自minipc的数据
/* 内部变量 ------------------------------------------------------------------*/
uint8_t Minipc_Rx_Buffer[MINIPC_RX_LEN];
/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		视觉数据解包
  * @param[in]	none
  * @param[out]	buff：数据接收数组	 
  * @retval		none	
*/

void Gimbal_MiniPC_Data_Get(uint8_t *buff)
{
	minipc_rx.frame_header  = buff[0];
	minipc_rx.frame_tail 	= buff[13];

	if((minipc_rx.frame_header == 0xAA) && (minipc_rx.frame_tail == 0xBB))
	{
		minipc_rx.yaw_vision_angle	 =  (int16_t)(buff[3] << 8 | buff[2])/1000.0f;
		minipc_rx.pitch_vision_angle =  (int16_t)(buff[5] << 8 | buff[4])/1000.0f;
		minipc_rx.roll_vision_angle  =  (int16_t)(buff[7] << 8 | buff[6])/1000.0f;
		minipc_rx.fire_status		 =	buff[8];
		minipc_rx.rotate_flag		 =	buff[9];
		minipc_rx.aimcenter_flag	 = 	buff[10];
		minipc_rx.direction          =  buff[11]; 
		minipc_rx.num                =  buff[12]; 
		if(buff[3]==0 && buff[2]==0 && buff[5]==0 && buff[4]==0)//视觉发过来的数据有时候会出现没识别到东西然后发过来角度都是零，但是发过来识别标志位仍然还是1的问题，视觉那边不去处理这个问题旧那就只好电控这边处理
		{
			minipc_rx.state_flag = 0;
		}
		else
		{
			minipc_rx.state_flag = buff[1];
		}
	}
}

/**
  * @brief		视觉数据发送
  * @param[in]	none
  * @param[out]	none
  * @retval		none		
*/
void Gimbal_MiniPC_Data_Send(void)
{
	// //发送频率降低为3分之1
    // static uint8_t cnt=0;
	// cnt++;
	// if(cnt<=3)
	// 	return;
	// else
	// 	cnt=0;
	
	// int16_t pitch_radian = IMU.pitch  * 1000;
	// int16_t yaw_radian   = IMU.yaw * 1000;
	
	// minipc_tx.frame_header  = 0xFF;
	// minipc_tx.mode		    = 0;
	// minipc_tx.shoot_speed	= Referee_Data.shooter_initial_speed*10;
	// minipc_tx.cmd1 			= pitch_radian >> 8;
	// minipc_tx.cmd2 		    = pitch_radian;
	// minipc_tx.cmd3			= yaw_radian >> 8;
	// minipc_tx.cmd4 		    = yaw_radian;
	// minipc_tx.frame_tail    = 0xFE;
	// if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)//自瞄模式（打装甲板）
	// 	minipc_tx.mode = 2;
	// if(Gimbal_Mode_Get()==AUTO_AIM_SMALL_BUFF_MODE)//自瞄模式（打小能量机关）
	// 	minipc_tx.mode = 1;
	// if(Gimbal_Mode_Get()==AUTO_AIM_BIG_BUFF_MODE)//自瞄模式（打大能量机关）
	// 	minipc_tx.mode = 3;
	// //通过串口发送数据给minipc
	// HAL_UART_Transmit_DMA(&MINIPC_HUART,(uint8_t *)&minipc_tx,sizeof(minipc_tx));
}





