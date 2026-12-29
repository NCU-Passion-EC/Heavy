#ifndef __MOTOR_DATA_H
#define __MOTOR_DATA_H

#include "motor_control.h"

/* -------------------------- 电机初始化数据 ---------------------------*/
//正方向与IMU的正方向完全一致，不知道的话可以调试看imu的正方向
#define GIMBAL_YAW_MIDDLE_ANGLE      -2.30124593f      //云台朝向正前方时，yaw轴电机编码器反馈的角度
#define GIMBAL_PITCH_MIDDLE_ANGLE    -2.64198637f      //云台朝向正前方时，pitch轴电机编码器反馈的角度
//发射
#define FRICTION_FIRST_SPEED_DEFAULT  3600.0f          //默认第一级摩擦轮目标转速，单位rpm（摩擦轮转速与实际弹速呈正相关关系，但不成正比关系，实际弹速还会受环境温度变化、摩擦轮磨损老化等影响）
#define FRICTION_SECOND_SPEED_DEFAULT 4800.0f          //默认第二级摩擦轮目录转速
#define DIAL_MAGAZINE_POS 			  1.35314f         //拨盘的一个弹槽位置（任意一个就行）
#define DIAL_CAPACITY                 6                //拨盘转一圈送的弹丸数
#define DIAL_REDUCTION_RATIO          1                //拨盘与拨盘电机输出轴的减速比，相当于拨盘转一圈拨盘电机输出轴转几圈
#define DIAL_SINGLE_SHOOT_ADD_POS    (2*3.1415926/DIAL_REDUCTION_RATIO/DIAL_CAPACITY)    //拨盘单发电机转动角度值，rad
//取头
#define TRACK_SPEED_DEFAULT  4000.0f    // 导轨2006电机默认目标转速，rpm
#define CLAMP_SPEED_DEFAULT  1000.0f    // 夹爪2006电机默认目标转速，rpm
/* -------------------------- 电机初始化数据 ---------------------------*/

//限位，如果某轴不需要限位就都给0(GIMBAL_YAW_LEFT_LIMIT_ANGLE一定比GIMBAL_YAW_RIGHT_LIMIT_ANGLE大，GIMBAL_PITCH_DOWN_LIMIT_ANGLE一定比GIMBAL_PITCH_UP_LIMIT_ANGLE大，负数比正数小，否则就是你搞错了)
#define GIMBAL_YAW_LEFT_LIMIT_ANGLE    0      //从上往下看云台yaw转到最左边时，Gimbal_Encoder_Yaw的角度
#define GIMBAL_YAW_RIGHT_LIMIT_ANGLE   0      //从上往下看云台yaw转到最右边时，Gimbal_Encoder_Yaw的角度
#define GIMBAL_PITCH_UP_LIMIT_ANGLE    -3.37474752f     //云台pitch转到最上边时，Gimbal_Encoder_Pitch的角度
#define GIMBAL_PITCH_DOWN_LIMIT_ANGLE  -2.360104273f    //云台pitch转到最下边时，Gimbal_Encoder_Pitch的角度  
//云台yaw，pitch轴电机编码器 角度，角速度
#define Gimbal_Encoder_Yaw              Yaw_Motor.Pos_Total
#define Gimbal_Encoder_Pitch            -Pitch_Motor.Pos_Total
#define Gimbal_Encoder_Yaw_Velocity     Yaw_Motor.Vel
#define Gimbal_Encoder_Pitch_Velocity   -Pitch_Motor.Vel
//云台yaw，pitch轴IMU 角度，角速度
#define Gimbal_IMU_Yaw       		IMU.yaw_total
#define Gimbal_IMU_Pitch    		IMU.pitch
#define Gimbal_IMU_Yaw_Velocity     IMU.gyro[2]
#define Gimbal_IMU_Pitch_Velocity   IMU.gyro[1]

/* 射频（拨盘）*/
#define DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME    200    //单发间的最小时间间隔，防止误触单位ms

// yaw、pitch 的 Get 来源指针，由本模块选择，供 motor_control 的 PID 计算读取
extern float *pYaw_Get_Pos;
extern float *pYaw_Get_Vel;
extern float *pPitch_Get_Pos;
extern float *pPitch_Get_Vel;

void Motor_Target_Init(void);
void Motor_Data_Update(void);

#endif
