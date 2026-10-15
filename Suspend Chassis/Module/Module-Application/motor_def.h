#ifndef __MOTOR_DEF_H
#define __MOTOR_DEF_H

#include "DM4340.h"
#include "M3508.h"

// 关节电机ID
#define LF_JOINT_MOTOR_CANID 0x11
#define RF_JOINT_MOTOR_CANID 0x12
#define RR_JOINT_MOTOR_CANID 0x13
#define LR_JOINT_MOTOR_CANID 0x14

#define LF_JOINT_MOTOR_MASTERID 0x311
#define RF_JOINT_MOTOR_MASTERID 0x312
#define RR_JOINT_MOTOR_MASTERID 0x313
#define LR_JOINT_MOTOR_MASTERID 0x314

// 轮毂电机ID
#define WHEEL_CONTROL_ID  0x200
#define Wheel_Motor_LF_ID 0x201
#define Wheel_Motor_RF_ID 0x202
#define Wheel_Motor_RR_ID 0x203
#define Wheel_Motor_LR_ID 0x204

#define TRACK_CONTROL_ID 0x1FF
#define TRACK_MOTOR_L_ID 0x205
#define TRACK_MOTOR_R_ID 0x206

// 关节电机编号
typedef enum
{
	LF_JOINT_MOTOR,
	RF_JOINT_MOTOR,
	RR_JOINT_MOTOR,
	LR_JOINT_MOTOR,
	
	NUM_OF_JOINT,
	
} JOINT_MOTOR_ORDER;

typedef enum
{
	LF_Wheel_MOTOR,
	RF_Wheel_MOTOR,
	RR_Wheel_MOTOR,
	LR_Wheel_MOTOR,
	
	NUM_OF_Wheel,
	
} Wheel_MOTOR_ORDER;

// 履带电机编号
typedef enum
{
	L_TRACK_MOTOR,
	R_TRACK_MOTOR,
	
	NUM_OF_TRACK,
	
} TRACK_MOTOR_ORDER;

extern DM4340_Pack_t Joint_Motor[NUM_OF_JOINT];
extern M3508_motor_measure_t Wheel_Motor[NUM_OF_Wheel];
extern M3508_motor_measure_t Track_Motor[NUM_OF_TRACK];

#endif
