/********************************************************************************/
#ifndef __CHASSIS_COMM_H
#define __CHASSIS_COMM_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"


#define CHASSIS_HCAN  hcan2     //用于双板通信的CAN

#define GIMBAL_REMOTE_ID  	0x110
#define GIMBAL_UI_ID	 	0x120
#define GIMBAL_OFFSET       -0.893000007


#define	REFEREE_DATA_CAN_ID 			0x130
	




typedef struct{
	
	uint8_t level;
	uint8_t shooter_barrel_cooling_val;
	uint16_t shooter_heat_limit ;
	uint16_t shooter_heat;
	float shooter_initial_speed;
	float shooter_initial_speed_last;
	
}Referee_Data_t;


void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num );
void Gimbal_Remote_Data_Send(void);
void Referee_Data_Conversion(uint8_t * Data);

extern Referee_Data_t Referee_Data;

#endif
