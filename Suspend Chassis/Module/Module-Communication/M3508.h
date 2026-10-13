#ifndef __M3508_H
#define __M3508_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "can.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define WHEEL_CONTROL_ID  0x200
#define Wheel_Motor_LF_ID 0x201
#define Wheel_Motor_RF_ID 0x202
#define Wheel_Motor_RR_ID 0x203
#define Wheel_Motor_LR_ID 0x204

#define TRACK_CONTROL_ID 0x1FF
#define TRACK_MOTOR_L_ID 0x205
#define TRACK_MOTOR_R_ID 0x206

#define M3508_REDUCTION_RATIO (3591.0f/187.0f)			// 原装减速箱减速比
#define M3508_CURRENT_MAPPING (20.0f / 16384.0f)		// 电流映射系数，单位A/bit
#define M3508_TQRQUE_CONST_WITHBOX 		0.3f			// 带减速箱电机转矩常数，单位N.m/A
#define M3508_TQRQUE_CONST_WITHOUTBOX	0.02f			// 无减速箱电机转矩常数，单位N.m/A
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
// 轮毂电机编号
typedef enum
{
	LF_Wheel_MOTOR,
	RF_Wheel_MOTOR,
	RR_Wheel_MOTOR,
	LR_Wheel_MOTOR,
	
	NUM_OF_Wheel,
	
} Wheel_MOTOR_ORDER;

// 履带电机编号
typedef enum
{
	L_TRACK_MOTOR,
	R_TRACK_MOTOR,
	
	NUM_OF_TRACK,
	
} TRACK_MOTOR_ORDER;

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

	float           total_angle_rad ; 			//总角度，单位rad
	float           speed_rad;        			//转速，单位rad/s
	float           output_total_angle_rad ; 	//输出轴总角度，单位rad
	float           output_speed_rad;        	//输出轴转速，单位rad/s
	float		    output_torque;    			//输出轴转矩，单位N.m
	
}M3508_motor_measure_t;

//减速箱的减速比为3591/187
/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern M3508_motor_measure_t Wheel_Motor[NUM_OF_Wheel];
extern M3508_motor_measure_t Track_Motor[NUM_OF_TRACK];
/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void M3508_Current_Control(CAN_HandleTypeDef * hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4);
void M3508_Torque_Control(CAN_HandleTypeDef * hcan, int16_t canid, float tq1, float tq2, float tq3, float tq4);
void M3508_Conversion(M3508_motor_measure_t *ptr,uint8_t CAN_RX_date[]);
#endif
