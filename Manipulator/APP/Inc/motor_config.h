#ifndef __MOTOR_CONFIG_H
#define __MOTOR_CONFIG_H

#include "M2006.h"
#include "DM4310.h"
#include "DM4340.h"
#include "DM8009.h"
#include "pid.h"

#define YAW_CANID    0x0a
#define PITCH1_CANID 0x0b
#define PITCH2_CANID 0x0c
#define PITCH3_CANID 0x0d
#define ROLL1_CANID  0x0e
#define M2006_CANID  0x200

#define YAW_MASTERID     0x6a
#define PITCH1_MASTERID  0x6b
#define PITCH2_MASTERID  0x6c
#define PITCH3_MASTERID  0x6d
#define ROLL1_MASTERID   0x6e
#define ROLL2_MASTERID   0x201
#define CLAMP_MASTERID   0x202

typedef struct
{
    pid_t pid;      // 单环直接用这个

    pid_t pid_pos;  // 双环用这两个
    pid_t pid_spe;

    float target_pos;
} Motor_Config_t;

extern M2006_motor_measure_t Roll2_Motor, Clamp_Motor;
extern DM4310_Pack_t Pitch3_Motor, Roll1_Motor;
extern DM4340_Pack_t Yaw_Motor, Pitch2_Motor;
extern DM8009_Pack_t Pitch1_Motor;
extern Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2, Clamp;

void Motor_Config_Init(void);
void Motor_Config_Update(void);

#endif
