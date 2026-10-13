#ifndef __M3508_H
#define __M3508_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define Friction_Motor_M_CAN_ID  0x203
#define Friction_Motor_L_CAN_ID  0x202
#define Friction_Motor_R_CAN_ID  0x204

#define M3508_REDUCTION_RATIO (3591.0f/187.0f)
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct{
	int16_t 		speed_rpm;		//转子转速
	int16_t  		real_current; 	//实际转矩电流
	int16_t  		given_current;	//给定转矩电流
	uint8_t  		temperature;	//电机温度
	uint16_t 		angle;			//转子机械角度abs angle range:[0,8191]
	uint16_t 		last_angle;		//上一次转子机械角度
	uint16_t		offset_angle;	//电机上电转子初始机械角度
	int32_t			round_cnt;		//电机转子转动圈数
	int32_t			total_angle;	//电机总转动圈数
	uint8_t			msg_cnt;		//CAN接收数据次数（用于获取电机转子初始角度）

	float           total_angle_rad ; //总角度，单位rad
	float           speed_rad;        //转速，单位rad/s
	float           output_total_angle_rad ; //输出轴总角度，单位rad
	float           output_speed_rad;        //输出轴转速，单位rad/s
	
}M3508_motor_measure_t;

//减速箱的减速比为3591/187
/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern 	M3508_motor_measure_t Friction_Motor_L,Friction_Motor_R,Friction_Motor_M;
/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void M3508_Current_Control( CAN_HandleTypeDef * hcan, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4);
void Get_Moto_Measure_M3508(M3508_motor_measure_t *ptr,uint8_t CAN_RX_date[]);
#endif
