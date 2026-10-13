#ifndef __OVERALL_TASK_H
#define __OVERALL_TASK_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "arm_math.h"
#include "mode_task.h"
#include "DM4310.h"
#include "pid.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/	
//所有有关pitch，yaw电机的角度，速度，扭矩（电流）的正负方向全在宏定义这里修改，其他地方别乱改，这里方向对了，其他方向也一定一定是对的
//正方向与IMU的正方向完全一致，不知道的话可以调试看imu的正方向
#define GIMBAL_YAW_MIDDLE_ANGLE      -2.30124593f      //云台朝向正前方时，yaw轴电机编码器反馈的角度
#define GIMBAL_PITCH_MIDDLE_ANGLE    -2.64198637f      //云台朝向正前方时，pitch轴电机编码器反馈的角度
//限位，如果某轴不需要限位就都给0(GIMBAL_YAW_LEFT_LIMIT_ANGLE一定比GIMBAL_YAW_RIGHT_LIMIT_ANGLE大，GIMBAL_PITCH_DOWN_LIMIT_ANGLE一定比GIMBAL_PITCH_UP_LIMIT_ANGLE大，负数比正数小，否则就是你搞错了)
#define GIMBAL_YAW_LEFT_LIMIT_ANGLE    0      //从上往下看云台yaw转到最左边时，Gimbal_Encoder_Yaw的角度
#define GIMBAL_YAW_RIGHT_LIMIT_ANGLE   0      //从上往下看云台yaw转到最右边时，Gimbal_Encoder_Yaw的角度
#define GIMBAL_PITCH_UP_LIMIT_ANGLE   -3.37474752f     //云台pitch转到最上边时，Gimbal_Encoder_Pitch的角度
#define GIMBAL_PITCH_DOWN_LIMIT_ANGLE  -2.360104273f      //云台pitch转到最下边时，Gimbal_Encoder_Pitch的角度
//云台yaw，pitch轴电机扭矩控制函数（为了便于移植与修改，这里使用宏函数）(电机的开关变量在这里起作用)
#define Gimbal_Yaw_Torque_Control(x)    DM4310P_Torque_Damp_Control(&hcan2,YAW_MOTOR_CAN_ID,Switch_Var.Yaw_Motor*x,Switch_Var.Yaw_Motor*0.1)   
#define Gimbal_Pitch_Torque_Control(x)   DM4310P_Torque_Damp_Control(&hcan1,PITCH_MOTOR_CAN_ID,-Switch_Var.Pitch_Motor*x,Switch_Var.Pitch_Motor*0.5)   
//云台yaw，pitch轴电机编码器 角度，角速度
#define Gimbal_Encoder_Yaw       Yaw_Motor.Pos_Total
#define Gimbal_Encoder_Pitch     -Pitch_Motor.Pos_Total
#define Gimbal_Encoder_Yaw_Velocity      Yaw_Motor.Vel
#define Gimbal_Encoder_Pitch_Velocity    -Pitch_Motor.Vel
//云台yaw，pitch轴IMU 角度，角速度
#define Gimbal_IMU_Yaw       		IMU.yaw_total
#define Gimbal_IMU_Pitch    		IMU.pitch
#define Gimbal_IMU_Yaw_Velocity     IMU.gyro[2]
#define Gimbal_IMU_Pitch_Velocity   IMU.gyro[1]

#define OVERALL_TASK_PERIOD  2//单位ms	
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct
{
	//分离模式目标的的yaw，pitch（编码器）
	float separation_yaw;
	float separation_pitch;
	//跟随模式目标的的yaw，pitch（IMU）
	float follow_yaw;
	float follow_pitch;
	
}Gimbal_Target_Angle_t;//角都为弧度制

typedef struct
{
	//分离模式获取的yaw，pitch（编码器）
	float separation_yaw;
	float separation_pitch;
	//跟随模式获取的yaw，pitch（IMU）
	float follow_yaw;
	float follow_pitch;
	//分离模式获取的yaw，pitch角速度（编码器）
	float separation_yaw_velocity;
	float separation_pitch_velocity;
	//跟随模式获取的yaw，pitch角速度（IMU）
	float follow_yaw_velocity;
	float follow_pitch_velocity;
	
}Gimbal_Get_Angle_t;//得到的角，角速度都为弧度制
typedef struct
{
	float target_yaw;
	float target_pitch;
	float get_yaw;
	float get_pitch;
	
}Gimbal_Watch_Angle_t;

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern pid_t Gimbal_InitMode_Yaw_PID,Gimbal_SeparationMode_Yaw_PID,Gimbal_FollowMode_Yaw_PID,Gimbal_AutoAimMode_Yaw_PID;//Yaw轴滑模位置控制结构体
extern pid_t Gimbal_InitMode_Pitch_PID,Gimbal_SeparationMode_Pitch_PID,Gimbal_FollowMode_Pitch_PID,Gimbal_AutoAimMode_Pitch_PID;//Pitch轴滑模位置控制结构体

extern pid_t * pGimbal_Yaw_PID;  //指向实际参与Yaw轴滑模位置控制计算的结构体指针
extern pid_t * pGimbal_Pitch_PID;//指向实际参与Pitch轴滑模位置控制计算的结构体指针

extern float * pGimbal_Yaw_Target_Angle ;//指向实际参与目标yaw
extern float * pGimbal_Pitch_Target_Angle;//指向实际参与目标pitch
extern float * pGimbal_Yaw_Get_Angle ;//指向实际参与当前yaw
extern float * pGimbal_Pitch_Get_Angle ;//指向实际参与当前pitch
extern float * pGimbal_Yaw_Get_Angle_Velocity;//指向实际参与当前yaw
extern float * pGimbal_Pitch_Get_Angle_Velocity;//指向实际参与当前pitch

extern Gimbal_Target_Angle_t Gimbal_Target_Angle;
extern Gimbal_Get_Angle_t Gimbal_Get_Angle;
	
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/

#endif


