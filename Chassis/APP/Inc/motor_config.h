#ifndef __MOTOR_CONFIG_H
#define __MOTOR_CONFIG_H

#include "M3508.h"
#include "DM4310.h"
#include "pid.h"

#define WHEEL_MOTOR_CANID 0x200
#define LF_WHEEL_MASTERID 0x201
#define RF_WHEEL_MASTERID 0x202
#define RR_WHEEL_MASTERID 0x203
#define LR_WHEEL_MASTERID 0x204

#define L_RISE_CANID  0x0a
#define R_RISE_CANID  0x0b
#define L_RISE_MASTERID   0x6a
#define R_RISE_MASTERID   0x6b

#define YAW_MOTOR_MASTERID 0x13
#define YAW_MIDDLE_ANGLE   0.0f   // rad

typedef struct {
    pid_t pid;      // 单环用这个变量
    pid_t pid_spe;  // 双环用这个和下面这个变量
    pid_t pid_pos;
    float target_spe;   // pid控速度
    float target_pos;   // pid控位置
} Motor_Config_t;

extern M3508_motor_measure_t LF_Wheel_Motor, RF_Wheel_Motor, RR_Wheel_Motor, LR_Wheel_Motor;
extern DM4310_Pack_t L_Rise_Motor, R_Rise_Motor;
extern DM4310_Pack_t Yaw_Motor;
extern Motor_Config_t LF_Wheel, RF_Wheel, RR_Wheel, LR_Wheel, L_Rise, R_Rise;

void Motor_Config_Init(void);
void Motor_Config_Update(void);

#endif
