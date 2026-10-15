#ifndef __SHOOT_TASK_H
#define __SHOOT_TASK_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "pid.h"
#include "can.h"
#include "motor_def.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
/* 开关 */
#define SHOOT_HEAT_CONTROL_SWITCH        ON  //热量控制开关
#define BULLET_SPEED_CLOSED_LOOP_SWITCH  OFF  //弹速闭环开关
#define VTRTUAL_HEAT_SWITCH        OFF  //虚拟热量开关
#define SLOW_DIAL_SWITCH        OFF     //慢速拨弹开关

//#define HEAT_CONTROL_RATE   0.9f//前馈热量控制的高速和低速连发状,给1则是完美情况下

/* 弹速 （摩擦轮）*/
#define BULLET_SPEED_TARGET       11.3f    //目标弹速，单位m/s（一般比当年规则限制的最大弹速低一点）
#define FRICTION_SPEED_DEFAULT 	  4420.0f  //默认摩擦轮目标转速，单位rpm（摩擦轮转速与实际弹速呈正相关关系，但不成正比关系，实际弹速还会受环境温度变化、摩擦轮磨损老化等影响）
/* 射频 （拨盘）*/

#define DIAL_MAGAZINE_POS 			1.93768692f     //拨盘的一个弹槽位置（任意一个就行）
#define DIAL_REVERSE_TIME 			600               //拨盘堵转后的反转时间，单位ms
#define DIAL_STALL_TIME  		1000				   //堵转判决时间，单位ms（拨盘超过这个时间基本不动则认为堵转）
#define DIAL_REDUCTION_RATIO    1     //拨盘与拨盘电机输出轴的减速比，相当于拨盘转一圈拨盘电机输出轴转几圈
#define DIAL_CAPACITY           6                 //拨盘转一圈送的弹丸数
#define DIAL_REVERSE_POS				(2*DIAL_SINGLE_SHOOT_ADD_POS)    //拨盘反转角度,单位rad
#define DIAL_SINGLE_SHOOT_ADD_POS     (2*3.1415926/DIAL_REDUCTION_RATIO/DIAL_CAPACITY)//拨盘单发电机转动角度值，rad
#define DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME    200    //单发间的最小时间间隔，防止误触单位ms
#define MAX_SHOOT_FREQUNCY    5//最大射频，单位发/秒 



//云台摩擦轮，拨盘电机电流控制函数、拨盘位置与转速（为了便于移植与修改，这里使用宏函数）
#define Gimbal_Friction_Current_Control(x,y,z)    M3508_Current_Control(&hcan1,M3508_CANID,0,Switch_Var.Friction_Motor*x,Switch_Var.Friction_Motor*z,Switch_Var.Friction_Motor*y)//x是左摩擦轮，y是右摩擦轮   
#define Gimbal_Dial_Current_Control(x)           DM4310_Torque_Damp_Control(&hcan2,DIAL_MOTOR_CAN_ID,Switch_Var.Dial_Motor*x,Switch_Var.Dial_Motor*0.5f)

#define Dial_Motor_Get_Pos           Dial_Motor.Pos_Total//rad
#define Dial_Motor_Get_Speed         Dial_Motor.Vel  //单位rad/s
#define Friction_Motor_L_Get_Speed   Friction_Motor_L.speed_rpm//单位转每分
#define Friction_Motor_R_Get_Speed   Friction_Motor_R.speed_rpm//单位转每分
#define Friction_Motor_M_Get_Speed   Friction_Motor_M.speed_rpm//单位转每分
//任务周期
#define SHOOT_TASK_PERIOD 5



/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef enum
{
	STOP_FIRE_MODE,          //停止开火
	CONTINUOUS_FIRE_MODE,    //持续开火
	SINGLE_FIRE_MODE,         //单发开火
	REVERSE_MODE,       //反转堵转
}Shoot_Mode_enum;      //云台发射模式
	
typedef struct
{
	//裁判系统获取
    uint16_t shooter_heat_limit;     			//当前机器人的热量最大限制
    uint16_t shooter_heat;         				//当前机器人的实时热量
	uint16_t shooter_barrel_cooling_value ;     //每秒冷却的热量
	uint16_t one_bullet_consume  ;              //一发弹丸消耗的热量
	//自己计算
	int16_t heat_remaining ;  				    //剩余热量，可能是负数
	int16_t safe_heat_remaining ;  				    //安全剩余热量,可能是负数
	
	
	uint32_t shoot_time ;    //当前时间，单位ms
	uint32_t max_shoot_time ;//前馈计算时间，单位ms

	uint8_t state_flag;//连续射击前馈热量控制标志位
	
	
	float shoot_freq;           //目标连发射频
	float max_shoot_freq;       //全速连发射频
	
	
	//射击出的总弹丸数
	int32_t bullet_num;  //根据这个来判断和记录拨盘转了几个槽，因为可能倒着转所以用int不用uint
	
	
	
}Shoot_Heat_Data_t; 


/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern pid_t Friction_Motor_L_Speed_PID,Friction_Motor_R_Speed_PID;
extern uint8_t Friction_Flag;//摩擦轮是否要开启标志位
extern uint8_t Dial_Flag;//拨盘是否要开启标志位
extern uint8_t Fire_Remote_Flag;
extern float Friction_Target_Speed;//摩擦轮转速
extern float Friction_Target_Speed_User;
extern Shoot_Heat_Data_t Shoot_Heat_Data;
extern uint8_t Dial_Choose_Flag;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Shoot_Mode_Change(uint8_t Mode);
uint8_t Shoot_Mode_Get(void);
#endif


