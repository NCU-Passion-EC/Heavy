#ifndef __MOTOR_DEF_H
#define __MOTOR_DEF_H

#include "M2006.h"
#include "M3508.h"
#include "GM6020.h"

extern M2006_motor_measure_t Pitch3_Motor;
extern M3508_motor_measure_t Pitch1_Motor, Pitch2_Motor, Roll1_Motor, Roll2_Motor;
extern GM6020_motor_measure_t Yaw_Motor;

#define PITCH1_MOTOR_MASTERID 0x201
#define PITCH2_MOTOR_MASTERID 0x202
#define ROLL1_MOTOR_MASTERID  0x203
#define ROLL2_MOTOR_MASTERID  0x204
#define YAW_MOTOR_MASTERID    0x205
#define PITCH3_MOTOR_MASTERID 0x206

#define M3508_MOTOR_CANID     0x200
#define M2006_MOTOR_CANID     0x200
#define GM6020_MOTOR_CANID    0x1FE

#endif
