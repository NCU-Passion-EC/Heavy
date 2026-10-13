#ifndef __MODE_TASK_H
#define __MODE_TASK_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define ON 1
#define OFF 0
				  
#define MODE_TASK_PERIOD 2//单位ms
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

typedef struct
{
    //射击
	uint8_t Frition;                //摩擦轮
	uint8_t Dial;                   //拨盘
	uint8_t Dial_Remote;            //遥控对拨盘的开关
	uint8_t Dial_MiniPC;            //MiniPC对拨盘的开关
	
	//电机
	uint8_t Yaw_Motor;              //Yaw电机
	uint8_t Pitch_Motor;            //Pitch电机
	uint8_t Friction_Motor;          //摩擦轮电机
	uint8_t Dial_Motor;             //拨盘电机
	
	
}Switch_Var_t;//开关变量(ON：1为开，OFF：0为关，不要给其他值)

typedef enum
{
    STOP_MODE,          //停止模式（所有电机失力）
	INIT_MODE,          //初始化模式（控制云台转到默认位置）
	FOLLOW_MODE,        //跟随模式（角度以IMU为准）
	SEPARATION_MODE,    //分离模式（角度以电机编码器为准）
	AUTO_AIM_ARMOR_MODE,     //自瞄模式（打装甲板）
	AUTO_AIM_SMALL_BUFF_MODE,      //自瞄模式（打小能量机关）
	AUTO_AIM_BIG_BUFF_MODE,      //自瞄模式（打大能量机关）
	TUNNEL_MODE,        //隧道模式（过狗洞）
	LITTLE_TOP_MODE,    //小陀螺模式（底盘自旋）

}Gimbal_Mode_enum;      //云台模式
/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Switch_Var_t Switch_Var;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
uint8_t Gimbal_Mode_Get(void);
uint8_t Gimbal_Mode_Last_Get(void);
uint8_t Gimbal_Mode_LLast_Get(void);
uint8_t Exit_Chassis_WholeStopMode(void);
void Chassis_SpecialMode_Choose(uint8_t Chassis_Mode);
void Gimbal_Mode_Change(uint8_t Mode);
void Shoot_Motor_Switch(uint8_t Friction_Motor_Switch,uint8_t Dial_Motor_Switch);

#endif


