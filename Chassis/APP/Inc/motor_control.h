#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include "mode_manager.h"
#include "bsp_can.h"

#define Wheel_Speed_Control(lf,rf,rr,lr) M3508_Current_Control(&hcan1, WHEEL_MOTOR_CANID,lf*Switch_Var.Wheel,rf*Switch_Var.Wheel,rr*Switch_Var.Wheel,lr*Switch_Var.Wheel)
#define Rise_Torque_Control(l,r)         M3508_Torque_Control(&hcan1, RISE_MOTOR_CANID,l*Switch_Var.Rise,r*Switch_Var.Rise,0,0)

void Motor_Control(void);

#endif
