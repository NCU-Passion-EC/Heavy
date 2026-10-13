#ifndef __DETECTION_TASK_H
#define __DETECTION_TASK_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DETECTION_TASK_PERIOD 5
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct 
{
	uint8_t Motor_Answer;  //电机有回应
	uint8_t Motor_Enable;  //电机使能
    uint8_t MiniPC;        //minipc是否回传消息（minipc有没有在正常通信）	
	uint8_t Dial_Stall;    //拨盘堵转
	uint8_t Rollover;      //翻车
	uint8_t Friction_Speed;//摩擦轮是否基本到达发射转速
	uint8_t Gimbal_Init;   //云台是否到达初始化位置
	uint8_t Friction_Current;//摩擦轮电流是否比较大（用来判断是否有弹丸经过摩擦轮）
	
	
	
}Detection_Flag_t;//检测标志位结构体

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

extern Detection_Flag_t Detection_Flag;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/

#endif


