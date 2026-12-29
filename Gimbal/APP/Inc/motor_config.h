#ifndef __MOTOR_CONFIG_H
#define __MOTOR_CONFIG_H

#include "DM4310.h"
#include "M3508.h"
#include "M2006.h"
#include "pid.h"

/* -------------------------- 电机ID ---------------------------*/
//CANID
#define YAW_MOTOR_CANID   0x003
#define PITCH_MOTOR_CANID 0x005
#define DIAL_MOTOR_CANID  0x002
#define FRICTION_FIRST_CANID    0x200
#define FRICTION_SECOND_CANID   0x1FF
#define TAKEHEAD_MOTOR_CANID    0x200
//MASTERID
#define YAW_MOTOR_MASTERID   0x013
#define PITCH_MOTOR_MASTERID 0x015
#define DIAL_MOTOR_MASTERID  0x006
#define FRICTION_MOTOR_M1_MASTERID  0x203
#define FRICTION_MOTOR_L1_MASTERID  0x202
#define FRICTION_MOTOR_R1_MASTERID  0x204
#define FRICTION_MOTOR_M2_MASTERID  0x207
#define FRICTION_MOTOR_L2_MASTERID  0x206
#define FRICTION_MOTOR_R2_MASTERID  0x208
#define TRACK_MOTOR_MASTERID        0x201
#define CLAMP_MOTOR_MASTERID        0x202

typedef struct
{
    pid_t *ppid;       // 因为电机全都用的单环，这里也不区分pid_speed和pid_pos了
    float *target;

} Motor_Config_t;

extern DM4310_Pack_t Yaw_Motor, Pitch_Motor, Dial_Motor;
extern M3508_motor_measure_t Friction_Motor_L1, Friction_Motor_R1, Friction_Motor_M1, Friction_Motor_L2, Friction_Motor_R2, Friction_Motor_M2;
extern M2006_motor_measure_t Track_Motor, Clamp_Motor;
extern Motor_Config_t L1Friction, R1Friction, M1Friction, L2Friction, R2Friction, M2Friction, Track, Clamp, Yaw, Pitch, Dial;

void Motor_Config_Init(void);
void Motor_Config_Update(void);

#endif
