#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include "mode_manager.h"
#include "bsp_can.h"

#define Wheel_Speed_Control(lf,rf,rr,lr)    M3508_Current_Control(&hcan1, WHEEL_MOTOR_CANID,lf*Switch_Var.Wheel,rf*Switch_Var.Wheel,rr*Switch_Var.Wheel,lr*Switch_Var.Wheel)
#define M_R_Rise_Speed_Control(rm,lm,rr,lr) M3508_Current_Control(&hcan1, RISE_MOTOR_CANID,rm*Switch_Var.Rise,lm*Switch_Var.Rise,rr*Switch_Var.Rise,lr*Switch_Var.Rise)
#define F_Rise_Speed_Control(f)             M3508_Current_Control(&hcan2, RISE_MOTOR_CANID,f*Switch_Var.Rise,0,0,0)

void Motor_Control(void);

#endif
