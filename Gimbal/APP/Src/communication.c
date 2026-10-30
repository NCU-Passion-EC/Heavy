/*******************************************************************************
  文 件 名   : auto_aim.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.10.20
  最近修改   : 
  功能描述   : 解包与发包
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "communication.h"
#include "usart.h"
#include "mode_manager.h"
#include "imu.h"
#include "bsp_usart.h"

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
	//发送频率降低为3分之1
    static uint8_t cnt=0;
	cnt++;
	if(cnt<=3)
		return;
	else
		cnt=0;
	
	int16_t pitch_radian = IMU.pitch  * 1000;
	int16_t yaw_radian   = IMU.yaw * 1000;
	
	minipc_tx.frame_header  = 0xFF;
	minipc_tx.mode		    = 0;
	// minipc_tx.shoot_speed	= Referee_Data.shooter_initial_speed*10;
	minipc_tx.cmd1 			= pitch_radian >> 8;
	minipc_tx.cmd2 		    = pitch_radian;
	minipc_tx.cmd3			= yaw_radian >> 8;
	minipc_tx.cmd4 		    = yaw_radian;
	minipc_tx.frame_tail    = 0xFE;
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)//自瞄模式（打装甲板）
		minipc_tx.mode = 2;
	if(Gimbal_Mode_Get()==AUTO_AIM_SMALL_BUFF_MODE)//自瞄模式（打小能量机关）
		minipc_tx.mode = 1;
	if(Gimbal_Mode_Get()==AUTO_AIM_BIG_BUFF_MODE)//自瞄模式（打大能量机关）
		minipc_tx.mode = 3;
	//通过串口发送数据给minipc
	HAL_UART_Transmit_DMA(&MINIPC_HUART,(uint8_t *)&minipc_tx,sizeof(minipc_tx));
}

/**
  * @brief		遥控器数据发送给底盘(CAN)
  * @param[in]  none
  * @param[out]	none
  * @retval		none
*/
void Gimbal_Remote_Data_Send(void)
{
	CAN_TxHeaderTypeDef	CAN_TxHeader;
	uint8_t CAN_TX_DATA[8];
	uint32_t CAN_Tx_Malibox;
	CAN_TxHeader.DLC = 0x08;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.StdId = GIMBAL_REMOTE_ID;
	
	CAN_TX_DATA[0] = Remote_Pack.key.v >> 8;
	CAN_TX_DATA[1] = Remote_Pack.key.v;
	CAN_TX_DATA[2] = Remote_Pack.rc.ch0 >> 8;
	CAN_TX_DATA[3] = Remote_Pack.rc.ch0;
	CAN_TX_DATA[4] = Remote_Pack.rc.ch1 >> 8;
	CAN_TX_DATA[5] = Remote_Pack.rc.ch1;
	CAN_TX_DATA[6] = Remote_Pack.rc.s1;
	CAN_TX_DATA[7] = Remote_Pack.rc.s2;

	HAL_CAN_AddTxMessage(&CHASSIS_HCAN, &CAN_TxHeader, CAN_TX_DATA, &CAN_Tx_Malibox);	
}

/**
  * @brief		云台-底盘通信（给底盘发送云台相关数据）
  * @param[out]	none	
  * @param[in]	云台模式：gimbal_mode，摩擦轮开启标志位：fri_flag, 摩擦轮速度： fri_speed，视觉识别标志位： autoaim_status					
  * @retval		none	
*/

void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num )
{			
	CAN_TxHeaderTypeDef  CANSend_Gimbal;
	uint8_t CAN_TX_DATA[8];
    uint32_t CAN_Tx_Malibox;
	CANSend_Gimbal.DLC = 0x08;
	CANSend_Gimbal.IDE = CAN_ID_STD;
	CANSend_Gimbal.RTR = CAN_RTR_DATA;
	CANSend_Gimbal.StdId = GIMBAL_UI_ID;

	CAN_TX_DATA[0] = gimbal_mode;
	CAN_TX_DATA[1] = fri_flag;
	CAN_TX_DATA[2] = fri_speed>>8;
	CAN_TX_DATA[3] = fri_speed;
	CAN_TX_DATA[4] = autoaim_recog_status;
	CAN_TX_DATA[5] = autoaim_fire_status;
	CAN_TX_DATA[6] = bullet_num>>8;
	CAN_TX_DATA[7] = bullet_num;

	HAL_CAN_AddTxMessage(&CHASSIS_HCAN, &CANSend_Gimbal, CAN_TX_DATA, &CAN_Tx_Malibox);
	
}	



/**
  * @brief      云台接收来自底盘的裁判系统数据
  * @param[in]  none
  * @param[out] 数据数组：Data     
  * @retval     none
*/
void Referee_Data_Conversion(uint8_t * Data)
{
	Referee_Data.shooter_initial_speed_last = Referee_Data.shooter_initial_speed;
    Referee_Data.level = Data[0];
	Referee_Data.shooter_barrel_cooling_val =(Data[1]<<8) + Data[2];
	Referee_Data.shooter_heat_limit =(Data[3]<<8) + Data[4];
	Referee_Data.shooter_heat = (Data[5]<<8) + Data[6];
	Referee_Data.shooter_initial_speed =  Data[7]/10.0f;
    
}
