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
	
	//电机
	bool Yaw_Motor;              //Yaw电机
	bool Pitch_Motor;            //Pitch电机
	bool Friction_Motor;         //摩擦轮电机
	bool Dial_Motor;             //拨盘电机
	
}Switch_Var_t;//开关变量(ON：1为开，OFF：0为关)

typedef enum
{
    STOP_MODE,          //停止模式（所有电机失力）
	INIT_MODE,          //初始化模式（控制云台转到默认位置）
	FOLLOW_MODE,        //跟随模式（角度以IMU为准）
	SEPARATION_MODE,    //分离模式（角度以电机编码器为准）
	AUTO_AIM_ARMOR_MODE,         //自瞄模式（打装甲板）
	AUTO_AIM_SMALL_BUFF_MODE,    //自瞄模式（打小能量机关）
	AUTO_AIM_BIG_BUFF_MODE,      //自瞄模式（打大能量机关）
	TUNNEL_MODE,        //隧道模式（过狗洞）
	LITTLE_TOP_MODE,    //小陀螺模式（底盘自旋）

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
