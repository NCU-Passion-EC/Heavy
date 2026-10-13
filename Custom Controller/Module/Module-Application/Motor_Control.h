#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "GM6020.h"
#include "M3508.h"
#include "M2006.h"

#define GM6020_Control(x)	GM6020_Torque_Control(&hcan1, 0x1FE, x, 0, 0, 0)
#define M2006_Control(x)	M2006_Torque_Control(&hcan1, 0x1FF, 0, 0, 0, x)
#define M3508_Control(x1,x2,x3,x4)	M3508_Torque_Control(&hcan1, 0x200, x1, x2, x3, x4)	

void Motor_PID_Init(void);
void FreeMode_Pos_Set(void);
void LockMode_Pos_Set(void);
void Lock_Pos_Get(void);
void Motor_Control(void);

#endif
