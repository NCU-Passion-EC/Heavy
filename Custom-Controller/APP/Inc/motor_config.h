#ifndef __MOTOR_CONFIG_H
#define __MOTOR_CONFIG_H

#include "M2006.h"
#include "M3508.h"
#include "GM6020.h"
#include "pid.h"

#define PITCH1_MOTOR_MASTERID 0x201
#define PITCH2_MOTOR_MASTERID 0x202
#define ROLL1_MOTOR_MASTERID  0x203
#define ROLL2_MOTOR_MASTERID  0x204
#define YAW_MOTOR_MASTERID    0x205
#define PITCH3_MOTOR_MASTERID 0x201

#define M3508_MOTOR_CANID     0x200
#define M2006_MOTOR_CANID     0x200
#define GM6020_MOTOR_CANID    0x1FE

typedef struct
{
    pid_t pid_speed;    // 速度环pid
    pid_t pid_pos;      // 位置环pid
    float target_pos;   // 目标位置
    float locked_pos;   // 锁定位置，需要主动记录
} Motor_Config_t;

extern M2006_motor_measure_t Pitch3_Motor;
extern M3508_motor_measure_t Pitch1_Motor, Pitch2_Motor, Roll1_Motor, Roll2_Motor;
extern GM6020_motor_measure_t Yaw_Motor;
extern Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2;

void Motor_PID_Init(void);
void Lock_Pos_Get(void);
void Motor_Target_Update(void);

#endif
