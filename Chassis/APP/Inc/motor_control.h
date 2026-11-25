#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include "mode_manager.h"
#include "bsp_can.h"

#define Wheel_Speed_Control(lf,rf,rr,lr) M3508_Current_Control(&hcan1, WHEEL_MOTOR_CANID,lf*Switch_Var.Wheel,rf*Switch_Var.Wheel,rr*Switch_Var.Wheel,lr*Switch_Var.Wheel)
#define L_Rise_Torque_Control(x)         DM4310_Torque_Damp_Control(&hcan1,L_RISE_CANID,Switch_Var.Rise*x,Switch_Var.Rise*x*0.1f)
#define R_Rise_Torque_Control(x)         DM4310_Torque_Damp_Control(&hcan1,R_RISE_CANID,Switch_Var.Rise*x,Switch_Var.Rise*x*0.1f)

void Motor_Control(void);

#endif
