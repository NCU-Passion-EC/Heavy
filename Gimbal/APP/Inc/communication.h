/*******************************************************************************
  文 件 名   : communication.h
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.10.20
  最近修改   : 
  功能描述   : 解包与发包
*******************************************************************************/
#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H
/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>
#include "usbd_cdc_if.h"
#include "can.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define MINIPC_HUART  huart6   
#define CHASSIS_HCAN  hcan2     //用于双板通信的CAN 


#define VISION_RX_BUFFER_SIZE  24 	//接收视觉数据时提供的数组大小
#define MINIPC_RX_LEN 14			//视觉传输数据的实际长度

#define VISION_OK  		2
#define VISION_BLOCK 	1
#define VISION_ERROR 	0

#define GIMBAL_REMOTE_ID  	0x110
#define GIMBAL_UI_ID	 	0x120
#define GIMBAL_OFFSET       -0.893000007
#define	REFEREE_DATA_CAN_ID 			0x130
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct
{
	uint8_t 		frame_header; 		    //帧头0xFF
	uint8_t 		state_flag;     		//当前状态：【0 未瞄准目标 】【 1识别到目标】
	uint8_t 		frame_tail; 	  	    //帧尾0xFE
	uint8_t			vision_block_flag;		//视觉卡死标志
	uint8_t			Identification_status;	//视觉识别状态
	
	uint8_t			fire_status;            //开火许可
	uint8_t 		rotate_flag;            //小陀螺
	uint8_t  		aimcenter_flag;         //打中心标志位（一般不用管）
	uint8_t        direction;               //方向（一般不用管）
	uint8_t num;
	
	
	
	float 			yaw_vision_angle;       //yaw
	float			pitch_vision_angle;     //pitch
	float			roll_vision_angle;      //roll（一般云台用的是二轴的，没有roll，故这个变量基本都是0，一般不用管）
	
}Minipc_Rx_Struct;

typedef struct {
	uint8_t 		frame_header; 		  //帧头0xFF
	uint8_t 		mode;								//mode
	uint8_t		    shoot_speed;				//shoot_speed,弹速
	uint8_t 		cmd1;     					//cmd1
	uint8_t 		cmd2;     					//cmd2 
	uint8_t 		cmd3;     					//cmd1
	uint8_t  		cmd4;     					//cmd2 	
	uint8_t 		aim_status;
	uint8_t 		frame_tail; 	  	  //帧尾0xFE
}__attribute__((packed))Minipc_Tx_Struct;

typedef struct{
	
	uint8_t level;
	uint8_t shooter_barrel_cooling_val;
	uint16_t shooter_heat_limit ;
	uint16_t shooter_heat;
	float shooter_initial_speed;
	float shooter_initial_speed_last;
	
}Referee_Data_t;

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Minipc_Rx_Struct minipc_rx, last_minipc_rx; //接收来自minipc的数据
extern Minipc_Tx_Struct minipc_tx; //发送给minipc的数据
extern uint8_t minipc_tx_mode;
extern uint8_t Minipc_Rx_Buffer[MINIPC_RX_LEN];
extern Referee_Data_t Referee_Data;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Gimbal_MiniPC_Data_Send(void);
void Gimbal_MiniPC_Data_Get(uint8_t *buff);
void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num );
void Gimbal_Remote_Data_Send(void);
void Referee_Data_Conversion(uint8_t * Data);

#endif


