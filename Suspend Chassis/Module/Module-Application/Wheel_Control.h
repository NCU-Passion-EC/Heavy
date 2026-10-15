#ifndef __WHEEL_CONTROL_H__
#define __WHEEL_CONTROL_H__

#include "motor_def.h"
#include "can.h"

typedef struct
{
    float Vx_set;  // 横向速度
    float Vy_set;  // 纵向速度
    float Wz_set;  // 旋转速度
} Chassis_Speed_t;  // 底盘的速度结构体

extern Chassis_Speed_t Chassis_Speed;  // 底盘的速度结构体

void Wheel_Motor_PID_Init(void);
void Wheel_Motor_Control(void);

#endif
