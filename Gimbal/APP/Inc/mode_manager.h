#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define ON  1
#define OFF 0

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct
{
    //射击
	bool Friction;               //摩擦轮
	bool Dial;                   //拨盘，拨盘总开关，决定是否发射
	bool Dial_Remote;            //遥控对拨盘的开关
	bool Dial_MiniPC;            //MiniPC对拨盘的开关
	bool Track;					 //履带
	bool Clamp;					 //夹爪
	
	//电机
	bool Yaw_Motor;              //Yaw电机
	bool Pitch_Motor;            //Pitch电机
	bool Friction_Motor;         //摩擦轮电机
	bool Dial_Motor;             //拨盘电机
	bool TakeHead_Motor;         //取头电机
	
}Switch_Var_t;//开关变量(ON：1为开，OFF：0为关)

typedef enum
{
    STOP_MODE,          //停止模式（所有电机失力）
	INIT_MODE,          //初始化模式（控制云台转到默认位置）
	FOLLOW_MODE,        //跟随模式（角度以IMU为准）
	SEPARATION_MODE,    //分离模式（角度以电机编码器为准）
	TAKEHEAD_MODE,		//取头模式
	AUTO_AIM_ARMOR_MODE,         //自瞄模式（打装甲板）

}Gimbal_Mode_enum;      //云台模式

typedef enum
{
	REMOTE_CONTROL,		//遥控控制
	SHOOT_CONTROL,		//发射控制
	MOUSEKEY_CONTROL,	//键鼠控制
}Gimbal_Control_Mode_enum;

typedef enum
{
	STOP_FIRE_MODE,         //停止开火
	SINGLE_FIRE_MODE,       //单发开火
	REVERSE_MODE,           //反转堵转
}Shoot_Mode_enum;  //云台发射模式

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Switch_Var_t Switch_Var;
extern Gimbal_Control_Mode_enum Control_Mode;

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Mode_Manager(void);
Gimbal_Mode_enum Gimbal_Mode_Get(void);
Shoot_Mode_enum Shoot_Mode_Get(void);

#endif
