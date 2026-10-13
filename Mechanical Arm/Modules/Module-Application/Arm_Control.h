#ifndef __ARM_CONTROL_H
#define __ARM_CONTROL_H

#include "pid.h"
#include "custom_data.h"
#include "M2006.h"
#include "DM4310.h"
#include "DM4340.h"
#include "DM8009.h"

#define Yaw_Motor_Control(x)	 	DM4340_MIT_Control(&hcan1,YAW_MOTOR_CANID,0,0,0,Switch.Yaw*x*0.1f,Switch.Yaw*x)
#define Pitch1_Motor_Control(x)	 	DM8009_MIT_Control(&hcan1,PITCH1_MOTOR_CANID,0,0,0,Switch.Pitch1*0.1f,Switch.Pitch1*x)
#define Pitch2_Motor_Control(x)	 	DM4340_MIT_Control(&hcan1,PITCH2_MOTOR_CANID,0,0,0,Switch.Pitch2*x*0.1f,Switch.Pitch2*x)

#define Pitch3_Motor_Control(x)		DM4310_MIT_Control(&hcan2,PITCH3_MOTOR_CANID,0,0,0,Switch.Pitch3*x*0.1f,Switch.Pitch3*x)
#define Roll1_Motor_Control(x)		DM4310_MIT_Control(&hcan2,ROLL1_MOTOR_CANID,0,0,0,Switch.Roll1*x*0.1f,Switch.Roll1*x)
#define M2006_Motor_Control(x,y)	M2006_Torque_Control(&hcan2,M2006_MOTOR_CANID,Switch.Roll2*x,Switch.Clamp*y,0,0)

#define CLAMP_OPEN_POS	0.00f
#define CLAMP_CLOSE_POS	3.14f

#define POS_GROWTH_FACTOR	0.002f

typedef enum
{
	OFF,
	ON,
} Switch_enum;	// 开关状态

typedef struct
{
	Switch_enum Yaw;
	Switch_enum Pitch1;
	Switch_enum Pitch2;
	Switch_enum Pitch3;
	Switch_enum Roll1;
	Switch_enum Roll2;
	Switch_enum Clamp;
} Switch_t;	// 电机开关

typedef enum
{
	Fault,
	Ready,
} Motor_State_Enum;

typedef struct
{
	float d_Yaw;
	float d_Pitch1;
	float d_Pitch2;
	float d_Pitch3;
} RC_Pos_Delta_t;

extern Motor_State_Enum Motor_State;
extern Switch_t Switch;
extern RC_Pos_Delta_t RC_Pos_Delta;

void Arm_Motor_PID_Init(void);
void Arm_Motor_PID_Calc(void);

void Arm_Motor_Enable(void);
void Arm_Motor_Zero_PosSet(void);
void Arm_Motor_Control(void);

void Arm_Init_POSET(void);
void Custom_Mode_POSET(Custom_Pack_t *pack);
void Remote_Mode_POSET(RC_Pos_Delta_t *d);

#endif
