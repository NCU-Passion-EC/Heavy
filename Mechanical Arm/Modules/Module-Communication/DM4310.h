#ifndef DM4310_H
#define DM4310_H

#include "can.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
// 电机ID
#define ROLL1_MOTOR_CANID		0x14
#define PITCH3_MOTOR_CANID		0x15

#define ROLL1_MOTOR_MASTERID	0x314
#define PITCH3_MOTOR_MASTERID	0x315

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
	
}DM4310_Pack_t;

//外部调用函数
void DM4310_Enable(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM4310_Disable(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM4310_ClearError(CAN_HandleTypeDef * hcan,uint16_t CANID);
void DM4310_MIT_Control(CAN_HandleTypeDef * hcan,uint16_t CANID, float pos, float vel, float kp, float kd, float tor);
void DM4310_Torque_Control(CAN_HandleTypeDef * hcan,uint16_t CANID,float Torque);
void DM4310_SetZeroPosition(CAN_HandleTypeDef * hcan,uint16_t CANID);

void DM4310_Conversion(DM4310_Pack_t* Pack,uint8_t* data);

extern DM4310_Pack_t Pitch3_Motor;
extern DM4310_Pack_t Roll1_Motor;


#endif
