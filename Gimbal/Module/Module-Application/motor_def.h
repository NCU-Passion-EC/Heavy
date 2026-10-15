#ifndef __MOTOR_DEF_H
#define __MOTOR_DEF_H

#include "M3508.h"
#include "DM4310.h"

#define YAW_MOTOR_CAN_ID   0x003
#define PITCH_MOTOR_CAN_ID 0x005
#define DIAL_MOTOR_CAN_ID  0x002

#define YAW_MOTOR_MST_ID   0x013
#define PITCH_MOTOR_MST_ID 0x015
#define DIAL_MOTOR_MST_ID  0x006

#define M3508_CANID 0x200
#define Friction_Motor_M_MASTERID  0x203
#define Friction_Motor_L_MASTERID  0x202
#define Friction_Motor_R_MASTERID  0x204

extern DM4310_Pack_t Yaw_Motor,Pitch_Motor,Dial_Motor;
extern M3508_motor_measure_t Friction_Motor_L,Friction_Motor_R,Friction_Motor_M;

#endif
