#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include <stdbool.h>
#include "imu.h"
#include "can.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/	
//所有有关pitch，yaw电机的角度/速度获取方向宏在 motor_data.h，扭矩/电流输出方向宏在本文件，修改方向时两处都要核对
//云台yaw，pitch轴电机扭矩控制函数（为了便于移植与修改，这里使用宏函数）(电机的开关变量在这里起作用)
#define Gimbal_Yaw_Torque_Control(x)     DM4310_Torque_Damp_Control(&hcan2,YAW_MOTOR_CANID,Switch_Var.Yaw_Motor*x,Switch_Var.Yaw_Motor*0.1)   
#define Gimbal_Pitch_Torque_Control(x)   DM4310_Torque_Damp_Control(&hcan1,PITCH_MOTOR_CANID,-Switch_Var.Pitch_Motor*x,Switch_Var.Pitch_Motor*0.5) 
#define Gimbal_Dial_Torque_Control(x)    DM4310_Torque_Damp_Control(&hcan2,DIAL_MOTOR_CANID,Switch_Var.Dial_Motor*x,Switch_Var.Dial_Motor*0.5f)
#define Gimbal_Friction_First_Current_Control(x,y,z)    M3508_Current_Control(&hcan1,FRICTION_FIRST_CANID,0,Switch_Var.Friction_Motor*x,Switch_Var.Friction_Motor*z,Switch_Var.Friction_Motor*y)//x是左摩擦轮，y是右摩擦轮   
#define Gimbal_Friction_Second_Current_Control(x,y,z)   M3508_Current_Control(&hcan1,FRICTION_SECOND_CANID,0,Switch_Var.Friction_Motor*x,Switch_Var.Friction_Motor*z,Switch_Var.Friction_Motor*y)//x是左摩擦轮，y是右摩擦轮   
#define TakeHead_Current_Control(x,y)	M2006_Current_Control(&hcan2,TAKEHEAD_MOTOR_CANID,Switch_Var.TakeHead_Motor*x,Switch_Var.TakeHead_Motor*y,0,0)//x是导轨，y是夹爪

//电机反馈获取
#define Dial_Motor_Get_Pos            Dial_Motor.Pos_Total//rad
#define Dial_Motor_Get_Speed          Dial_Motor.Vel  //单位rad/s
#define Friction_Motor_L1_Get_Speed   Friction_Motor_L1.speed_rpm//单位转每分
#define Friction_Motor_R1_Get_Speed   Friction_Motor_R1.speed_rpm//单位转每分
#define Friction_Motor_M1_Get_Speed   Friction_Motor_M1.speed_rpm//单位转每分
#define Friction_Motor_L2_Get_Speed   Friction_Motor_L2.speed_rpm//单位转每分
#define Friction_Motor_R2_Get_Speed   Friction_Motor_R2.speed_rpm//单位转每分
#define Friction_Motor_M2_Get_Speed   Friction_Motor_M2.speed_rpm//单位转每分
#define Track_Motor_Get_Speed         Track_Motor.speed_rpm//rpm
#define Clamp_Motor_Get_Speed		  Clamp_Motor.speed_rpm//rpm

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
	//裁判系统获取
    uint16_t shooter_heat_limit;     			//当前机器人的热量最大限制
    uint16_t shooter_heat;         				//当前机器人的实时热量
	uint16_t shooter_barrel_cooling_value ;     //每秒冷却的热量
	uint16_t one_bullet_consume  ;              //一发弹丸消耗的热量
	//自己计算得到
	int16_t heat_remaining ;  				    //剩余热量，可能是负数
	int16_t safe_heat_remaining ;  				//安全剩余热量,可能是负数
    
	uint32_t shoot_time ;       //当前时间，单位ms
	uint32_t max_shoot_time ;   //前馈计算时间，单位ms
	uint8_t  state_flag;        //连续射击前馈热量控制标志位
	float    shoot_freq;        //目标连发射频
	float    max_shoot_freq;    //全速连发射频
	int32_t  bullet_num;        //打出的总弹丸数，根据这个来判断和记录拨盘转了几个槽，因为可能倒着转所以用int不用uint

}Shoot_Heat_Data_t; 

extern Shoot_Heat_Data_t Shoot_Heat_Data;
extern Gimbal_Target_Angle_t Gimbal_Target_Angle;
extern bool Reverse_Flag;

void Motor_Control(void);

#endif
