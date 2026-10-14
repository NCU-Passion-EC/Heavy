#ifndef __M2006_H
#define __M2006_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "fdcan.h"
#include "bsp_fdcan.h"
#include "stdbool.h"

/* 本模块向内部提供的宏定义 -------------------------------------------------*/
#define M2006_CANID   0x200
#define Clamp_MASTERID   0x201
#define ROLL2_MASTERID   0x202

#define M2006_REDUCTION_RATIO           (36.1f)                     // 原装减速箱减速比
#define M2006_CURRENT_MAPPING           (10.0f / 10000.0f)          // 电流映射系数，单位A/bit（C610：10000对应10A）
#define M2006_TQRQUE_CONST_WITHBOX      0.18f                       // 带减速箱输出轴转矩常数，单位N·m/A
#define M2006_TQRQUE_CONST_WITHOUTBOX   (0.18f / M2006_REDUCTION_RATIO) // 转子转矩常数，单位N·m/A（近似）
#define M2006_MAX_TORQUE                (M2006_TQRQUE_CONST_WITHBOX * 10.0f) // 1.8 N·m

//单位转换宏定义 
#define radian2coder 			(double)1303.7972 		//弧度到编码器 radian2coder = 8192/2*pi
#define angle2coder 			(double)22.75555		//角度到编码器 angle2coder  = 8192/360
#define coder2radian            (double)0.00076699		//编码器到弧度 coder2radian = 2*pi/8192
#define coder2angle				(double)0.04394531		//编码器到角度 coder2angle  = 360/8192
#define angle2radian            (double)0.01745329      //角度到弧度   angle2radian = 2*pi/360
#define radian2angle            (double)57.2957795      //弧度到角度   radian2angle = 360/2*pi]
#define rpm2radian              (double)9.54929659      //rpm到弧度   rpm2radian = 60/2*pi   【这是用的是倒数，所以要用该宏定义去除转速: speed_rad = speed_rpm / rpm2radian】
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct{
	int16_t 		speed_rpm;		                //转子转速
	int16_t  		real_current; 	                //实际转矩电流
	int16_t  		given_current;	                //给定转矩电流
	uint8_t  		temperature;	                //电机温度
	uint16_t 		angle;			                //转子机械角度abs angle range:[0,8191]
	uint16_t 		last_angle;		                //上一次转子机械角度
	uint16_t		offset_angle;	                //电机上电转子初始机械角度
	int32_t			round_cnt;		                //电机转子转动圈数
	int32_t			total_angle;	                //电机总转动圈数，编码器单位
	uint8_t			msg_cnt;	                    //收到报文计数, 每帧自增, 用于掉线保护(和 M3508 一致)

	float           total_angle_rad ;               //总角度，单位rad
	float           speed_rad;                      //转速，单位rad/s
	float           output_total_angle_rad ;        //输出轴总角度，单位rad
	float           output_speed_rad;               //输出轴转速，单位rad/s
	float           offset_angle_rad;               //上电初始角度，单位rad
	bool            offset_valid;                   //是否记录初始角度
}M2006_motor_measure_t;
/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern M2006_motor_measure_t M2006_Measure;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void M2006_Conversion(M2006_motor_measure_t *ptr,FDCAN_RxFrame_TypeDef* ptr1);
HAL_StatusTypeDef M2006_Current_Control(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,uint16_t id,int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4);
HAL_StatusTypeDef M2006_Torque_Control(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,uint16_t id,float tq1, float tq2, float tq3, float tq4);

#endif
