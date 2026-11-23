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
#define FRICTION_MOTOR_M2_MASTERID  0x206
#define FRICTION_MOTOR_L2_MASTERID  0x207
#define FRICTION_MOTOR_R2_MASTERID  0x208
#define TRACK_MOTOR_MASTERID        0x201
#define CLAMP_MOTOR_MASTERID        0x202
/* -------------------------- 电机ID ---------------------------*/

/* -------------------------- 电机初始角度相关 ---------------------------*/
//正方向与IMU的正方向完全一致，不知道的话可以调试看imu的正方向
#define GIMBAL_YAW_MIDDLE_ANGLE      -2.30124593f      //云台朝向正前方时，yaw轴电机编码器反馈的角度
#define GIMBAL_PITCH_MIDDLE_ANGLE    -2.64198637f      //云台朝向正前方时，pitch轴电机编码器反馈的角度
//发射
#define FRICTION_FIRST_SPEED_DEFAULT  4420.0f          //默认第一级摩擦轮目标转速，单位rpm（摩擦轮转速与实际弹速呈正相关关系，但不成正比关系，实际弹速还会受环境温度变化、摩擦轮磨损老化等影响）
#define FRICTION_SECOND_SPEED_DEFAULT 5000.0f          //默认第二级摩擦轮目录转速
#define DIAL_MAGAZINE_POS 			  1.93768692f      //拨盘的一个弹槽位置（任意一个就行）
#define DIAL_CAPACITY                 6                //拨盘转一圈送的弹丸数
#define DIAL_REDUCTION_RATIO          1                //拨盘与拨盘电机输出轴的减速比，相当于拨盘转一圈拨盘电机输出轴转几圈
#define DIAL_SINGLE_SHOOT_ADD_POS    (2*3.1415926/DIAL_REDUCTION_RATIO/DIAL_CAPACITY)    //拨盘单发电机转动角度值，rad
//取头
#define TRACK_SPEED_DEFAULT  4000.0f    // 导轨2006电机默认目标转速，rpm
#define CLAMP_SPEED_DEFAULT  1000.0f    // 夹爪2006电机默认目标转速，rpm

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
void Motor_Target_Output(void);

#endif
