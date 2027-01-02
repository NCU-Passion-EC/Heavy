#ifndef __MOTOR_DATA_H
#define __MOTOR_DATA_H

#include "motor_config.h"

/* -------------------------- 电机初始化数据 ---------------------------*/
#define YAW_MIDDLE_ANGLE   0.0f   // rad

#define RISE_MOTOR_SPEED_DEFAULT 2000.0f // rpm

/* -------------------------- 电机初始化数据 ---------------------------*/

void Motor_Target_Init(void);
void Motor_Data_Update(void);

#endif
