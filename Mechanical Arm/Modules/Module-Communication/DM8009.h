#ifndef DM8009_H
#define DM8009_H

#include "can.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
// 电机ID
#define PITCH1_MOTOR_CANID		0x12
#define PITCH1_MOTOR_MASTERID	0x312

typedef struct
{
	uint8_t ID;     //电机ID，取CAN_ID的低8位(即Master ID)
	uint8_t Error;  //故障码：1——正常，8——超压，9——欠压，A——过电流，B——MOS 过温，C——电机线圈过温，D——通讯丢失，E——过载
	float Pos;      //表示电机的位置, 单位rad (-PI~PI)
	float Vel;      //表示电机的速度, 单位rad每秒
	float Tor;      //表示电机的扭矩，单位NM
	float Tmos;     //表示驱动上 MOS 的平均温度，单位℃
	float Tcoil;    //表示电机内部线圈的平均温度，单位℃
	
	float Vel_Last;
	float Pos_Last; //表示电机的上次位置
	float Pos_Total;//上电后电机相对零点所转动过的总角度
	
	int32_t  cnt;   //转圈计数
	
}DM8009_Pack_t;

//外部调用函数
void DM8009_Enable(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM8009_Disable(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM8009_ClearError(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM8009_MIT_Control(CAN_HandleTypeDef * hcan,uint16_t CANID, float pos, float vel, float kp, float kd, float tor);
void DM8009_Torque_Control(CAN_HandleTypeDef * hcan,uint16_t CANID,float Torque);
void DM8009_SetZeroPosition(CAN_HandleTypeDef * hcan,uint16_t CANID);

void DM8009_Conversion(DM8009_Pack_t* Pack,uint8_t* data);

extern DM8009_Pack_t Pitch1_Motor;


#endif
