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

#define RISE_MOTOR_CANID 0x1FF
#define RM_RISE_MASTERID 0x205  // 放CAN1
#define LM_RISE_MASTERID 0x206
#define RR_RISE_MASTERID 0x207
#define LR_RISE_MASTERID 0x208
#define F_RISE_MASTERID  0x205  // 放CAN2

#define YAW_MOTOR_MASTERID 0x13

typedef struct {
    pid_t pid;      // 单环用这个变量
    pid_t pid_spe;  // 双环用这个和下面这个变量
    pid_t pid_pos;
    float target_spe;   // pid控速度
    float target_pos;   // pid控位置
    bool stall;         // 堵转锁存标志
    uint8_t stall_cnt;  // 连续判堵计数，防止启动瞬间误判
} Motor_Config_t;

extern M3508_motor_measure_t LF_Wheel_Motor, RF_Wheel_Motor, RR_Wheel_Motor, LR_Wheel_Motor, F_Rise_Motor, RM_Rise_Motor, LM_Rise_Motor, RR_Rise_Motor, LR_Rise_Motor;
extern Motor_Config_t LF_Wheel, RF_Wheel, RR_Wheel, LR_Wheel, F_Rise, RM_Rise, LM_Rise, RR_Rise, LR_Rise;
extern DM4310_Pack_t Yaw_Motor;
extern pid_t FollowMode_PID;   // 跟随模式 yaw 角差 PID，由 motor_data 使用

void Motor_Config_Init(void);
void Motor_Config_Update(void);

#endif
