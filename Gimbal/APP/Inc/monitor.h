#ifndef __MONITOR_H
#define __MONITOR_H

#include <stdint.h>
#include <stdbool.h>

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DIAL_STALL_TIME  		    1000		      //堵转判决时间，单位ms（拨盘超过这个时间基本不动则认为堵转）

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct 
{
    bool MiniPC;        //minipc是否回传消息（minipc有没有在正常通信）
	bool Dial_Stall;    //拨盘堵转
	bool Friction_Speed;//摩擦轮是否基本到达发射转速
	bool Friction_Current;//摩擦轮电流是否比较大（用来判断是否有弹丸经过摩擦轮），对大弹丸来说用不着但是先放着
	bool Gimbal_Init;   //云台是否到达初始化位置
	bool Track_Stall;    //导轨堵转
	bool Clamp_Stall;    //夹爪堵转
	
}Detection_Flag_t;//检测标志位结构体

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Detection_Flag_t Detection_Flag;

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Monitor(void);

#endif
