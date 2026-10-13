#ifndef DM4310_H
#define DM4310_H

#include "can.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define CMD_MOTOR_MODE      0x01
#define CMD_RESET_MODE      0x02
#define CMD_ZERO_POSITION   0x03
#define CMD_CLEAR_ERROR     0x04

//canID

#define YAW_MOTOR_CAN_ID   0x003
#define PITCH_MOTOR_CAN_ID 0x005
#define DIAL_MOTOR_CAN_ID  0x002

#define YAW_MOTOR_MST_ID   0x013
#define PITCH_MOTOR_MST_ID 0x015
#define DIAL_MOTOR_MST_ID  0x006
//当使用不同的模式时，把CANID加上对应模式的值作为真正发送的ID
#define MIT_MODE 	0x000
#define POS_MODE	0x100
#define SPEED_MODE	0x200


#define P_MIN -3.1415926f
#define P_MAX 3.1415926f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f




typedef struct
{
	uint8_t ID;     //电机ID，取CAN_ID的低8位(即Master ID)
	uint8_t Error;  //故障码：1——正常，8——超压，9——欠压，A——过电流，B——MOS 过温，C——电机线圈过温，D——通讯丢失，E——过载
	float Pos;      //表示电机的位置, 单位rad (-PI~PI)
	float Vel;      //表示电机的速度, 单位rad每秒
	float Tor;      //表示电机的扭矩，单位NM
	float Tmos;     //表示驱动上 MOS 的平均温度，单位℃
	float Tcoil;    //表示电机内部线圈的平均温度，单位℃
	
	float Pos_Last; //表示电机的上次位置
	float Pos_Total;//上电后电机相对零点所转动过的总角度
	
	int32_t cnt;    //转圈计数
	uint32_t msg_cnt;
}DM4310P_Pack_t;


//外部调用函数
void DM4310P_Init(void);
void DM4310P_Enable(CAN_HandleTypeDef * hcan,uint16_t ID);
void DM4310P_Disable(CAN_HandleTypeDef * hcan,uint16_t ID);
void DM4310P_ClearError(CAN_HandleTypeDef * hcan,uint16_t ID);
void DM4310P_MIT_Control(CAN_HandleTypeDef * hcan,uint16_t ID, float pos, float vel, float kp, float kd, float tor);
void DM4310P_Torque_Control(CAN_HandleTypeDef * hcan,uint16_t ID,float Torque);
void DM4310P_SetZeroPosition(CAN_HandleTypeDef * hcan,uint16_t ID);
void DM4310P_Torque_Damp_Control(CAN_HandleTypeDef * hcan,uint16_t ID,float Torque,float Damp);
void DM4310P_Conversion(DM4310P_Pack_t* Pack,uint8_t* data);

extern DM4310P_Pack_t Yaw_Motor,Pitch_Motor,Dial_Motor;


#endif
