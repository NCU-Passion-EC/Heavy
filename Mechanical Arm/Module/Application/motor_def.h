#ifndef __MOTOR_DEF_H
#define __MOTOR_DEF_H

#include "M2006.h"
#include "DM4310.h"
#include "DM4340.h"
#include "DM8009.h"

#define YAW_CANID    0x05
#define PITCH1_CANID 0x02
#define PITCH2_CANID 0x03
#define PITCH3_CANID 0x06
#define ROLL1_CANID  0x04
#define M2006_CANID   0x200

#define YAW_MASTER_ID 0x305
#define PITCH1_MASTER_ID 0x302
#define PITCH2_MASTER_ID 0x303
#define PITCH3_MASTER_ID 0x306
#define ROLL1_MASTER_ID  0x304
#define ROLL2_MASTERID   0x202
#define Clamp_MASTERID   0x201

extern DM8009_Pack_t Yaw_Measure, Pitch1_Measure;
extern DM4340_Pack_t Pitch2_Measure;
extern DM4310_Pack_t Roll1_Measure, Pitch3_Measure;

#endif
