#ifndef __MOTOR_CONFIG_H
#define __MOTOR_CONFIG_H

#include "DM4310.h"
#include "M3508.h"
#include "pid.h"

/* -------------------------- 电机ID ---------------------------*/
//CANID
#define YAW_MOTOR_CANID   0x003
#define PITCH_MOTOR_CANID 0x005
#define DIAL_MOTOR_CANID  0x002
#define FRICTION_CANID    0x200
//MASTERID
#define YAW_MOTOR_MASTERID   0x013
#define PITCH_MOTOR_MASTERID 0x015
#define DIAL_MOTOR_MASTERID  0x006
#define Friction_Motor_M_MASTERID  0x203
#define Friction_Motor_L_MASTERID  0x202
#define Friction_Motor_R_MASTERID  0x204
/* -------------------------- 电机ID ---------------------------*/

/* -------------------------- 电机初始角度相关 ---------------------------*/
//正方向与IMU的正方向完全一致，不知道的话可以调试看imu的正方向
#define GIMBAL_YAW_MIDDLE_ANGLE      -2.30124593f      //云台朝向正前方时，yaw轴电机编码器反馈的角度
#define GIMBAL_PITCH_MIDDLE_ANGLE    -2.64198637f      //云台朝向正前方时，pitch轴电机编码器反馈的角度
//发射
#define FRICTION_SPEED_DEFAULT 	      4420.0f          //默认摩擦轮目标转速，单位rpm（摩擦轮转速与实际弹速呈正相关关系，但不成正比关系，实际弹速还会受环境温度变化、摩擦轮磨损老化等影响）
#define DIAL_MAGAZINE_POS 			  1.93768692f      //拨盘的一个弹槽位置（任意一个就行）
#define DIAL_CAPACITY                 6                //拨盘转一圈送的弹丸数
#define DIAL_REDUCTION_RATIO          1                //拨盘与拨盘电机输出轴的减速比，相当于拨盘转一圈拨盘电机输出轴转几圈
#define DIAL_REVERSE_POS			 (2*DIAL_SINGLE_SHOOT_ADD_POS)                       //拨盘反转角度,单位rad
#define DIAL_SINGLE_SHOOT_ADD_POS    (2*3.1415926/DIAL_REDUCTION_RATIO/DIAL_CAPACITY)    //拨盘单发电机转动角度值，rad

typedef struct
{
    pid_t *ppid;       // 因为电机全都用的单环，这里也不区分pid_speed和pid_pos了
    float *target;

} Motor_Config_t;

extern DM4310_Pack_t Yaw_Motor, Pitch_Motor, Dial_Motor;
extern M3508_motor_measure_t Friction_Motor_L, Friction_Motor_R, Friction_Motor_M;
extern Motor_Config_t LFriction, RFriction, MFriction, Yaw, Pitch, Dial;

void Motor_Config_Init(void);
void Motor_Config_Update(void);

#endif
