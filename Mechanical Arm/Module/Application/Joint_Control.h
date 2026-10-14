#ifndef __JOINT_CONTROL_H
#define __JOINT_CONTROL_H

#include "DM4310.h"
#include "DM4340.h"
#include "DM8009.h"
#include "M2006.h"



typedef enum
{
	Fault,
	Ready,
} Motor_Enable_Status_Enum;

typedef enum{
	DEFAULT_MODE,
	REMOTE_MODE,
} Mode_Status_Enum;

typedef struct
{
	float d_Yaw;
	float d_Pitch1;
	float d_Pitch2;
	float d_Roll1;
} RC_Pos_Delta_t;

typedef struct{
    uint8_t Mode_Status;
    uint8_t Joint_Init_Status;
	uint8_t IsAllEnable;
    uint8_t Enable_List[7];
} Arm_Status_t;

extern Arm_Status_t Arm_Status;

extern Motor_Enable_Status_Enum Motor_Enable_Status;
extern RC_Pos_Delta_t RC_Pos_Delta;
// 电机PID计算
void Joint_Motor_PID_Init(void);
void Joint_Motor_PID_Calc(void);
// 电机命令
void Joint_Motor_Enable(void);
void Joint_Motor_Disable(void);
void Joint_Motor_SetZeroPosition(void);
// 电机控制
void Joint_Motor_Control(void);
void Remote_Mode_SetTarget(RC_Pos_Delta_t *d);

#endif

