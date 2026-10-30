#ifndef __MONITOR_H
#define __MONITOR_H

#include <stdint.h>
#include <stdbool.h>

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct 
{
	bool Motor_Answer;  //电机有回应
	bool Motor_Enable;  //电机使能
    bool MiniPC;        //minipc是否回传消息（minipc有没有在正常通信）	
	bool Dial_Stall;    //拨盘堵转
	bool Rollover;      //翻车
	bool Friction_Speed;//摩擦轮是否基本到达发射转速
	bool Gimbal_Init;   //云台是否到达初始化位置
	bool Friction_Current;//摩擦轮电流是否比较大（用来判断是否有弹丸经过摩擦轮）
	
}Detection_Flag_t;//检测标志位结构体

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Detection_Flag_t Detection_Flag;

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Monitor(void);

#endif
