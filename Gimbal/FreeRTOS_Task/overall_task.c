/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : Overall_Task
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   : 
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "overall_task.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "imu_task.h"
#include "mode_task.h"
#include "motor_def.h"
#include "detection_task.h"
#include "chassis_comm.h"
#include "pid.h"
#include "auto_aim.h"
#include "math.h"
#include "shoot_task.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/
Gimbal_Target_Angle_t Gimbal_Target_Angle;//目标的yaw，pitch
Gimbal_Get_Angle_t    Gimbal_Get_Angle;//当前的yaw，pitch
volatile Gimbal_Watch_Angle_t  Gimbal_Watch_Angle;//乘1000倍用于jscope观察的

pid_t Gimbal_InitMode_Yaw_PID,Gimbal_SeparationMode_Yaw_PID,Gimbal_FollowMode_Yaw_PID,Gimbal_AutoAimMode_Yaw_PID;//Yaw轴位置控制结构体
pid_t Gimbal_InitMode_Pitch_PID,Gimbal_SeparationMode_Pitch_PID,Gimbal_FollowMode_Pitch_PID,Gimbal_AutoAimMode_Pitch_PID;//Pitch轴位置控制结构体
pid_t * pGimbal_Yaw_PID = NULL;  //指向实际参与Yaw轴位置控制计算的结构体指针
pid_t * pGimbal_Pitch_PID = NULL;//指向实际参与Pitch轴位置控制计算的结构体指针
/* 内部变量 ------------------------------------------------------------------*/
float Yaw_Motor_Torque;//yaw轴电机输出扭矩
float Pitch_Motor_Torque;//pitch轴电机输出扭矩

float * pGimbal_Yaw_Target_Angle  = NULL;//指向实际参与目标yaw
float * pGimbal_Pitch_Target_Angle = NULL;//指向实际参与目标pitch
float * pGimbal_Yaw_Get_Angle  = NULL;//指向实际参与当前yaw
float * pGimbal_Pitch_Get_Angle = NULL;//指向实际参与当前pitch
float * pGimbal_Yaw_Get_Angle_Velocity  = NULL;//指向实际参与当前yaw
float * pGimbal_Pitch_Get_Angle_Velocity = NULL;//指向实际参与当前pitch

/* 内部函数原型声明 ----------------------------------------------------------*/
void Gimbal_Motor_Enable(void);
void Gimbal_PID_Position_Init(void);
void Gimbal_Data_Init(void);
void Gimbal_Data_Update(void);
void Gimbal_Target_Angle_Limit(void);
/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		整体控制任务
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  none             
*/
void Overall_Task(void *argument) 
{
  /* USER CODE BEGIN Overall_Task */   
    TickType_t previousWakeTime = xTaskGetTickCount();
    Gimbal_Data_Init();
	Gimbal_PID_Position_Init();
	BSP_CAN_Init();
	BSP_USART_Init();
	Gimbal_Motor_Enable();
  /* Infinite loop */
  for(;;)     
  {
	  //时刻确保电机使能
	  Gimbal_Motor_Enable();
	  //数据更新
	  Gimbal_Data_Update();
	  //电机控制值计算
	  Yaw_Motor_Torque   = PID_Improve_Calc(pGimbal_Yaw_PID  , *pGimbal_Yaw_Get_Angle  ,*pGimbal_Yaw_Get_Angle_Velocity  , *pGimbal_Yaw_Target_Angle  );
	  Pitch_Motor_Torque = PID_Improve_Calc(pGimbal_Pitch_PID, *pGimbal_Pitch_Get_Angle,*pGimbal_Pitch_Get_Angle_Velocity, *pGimbal_Pitch_Target_Angle);
	  //电机通信
	  Gimbal_Yaw_Torque_Control(Yaw_Motor_Torque);// 
	  Gimbal_Pitch_Torque_Control((Pitch_Motor_Torque));// 
	  //minipc通信
	  Gimbal_MiniPC_Data_Send();
	  //给底盘发遥控数据
      Gimbal_Remote_Data_Send();
	  //给底盘发UI数据
	  Gimbal_UI_Data_Send(Gimbal_Mode_Get(), Friction_Flag, (uint16_t)Friction_Target_Speed, minipc_rx.state_flag,minipc_rx.fire_status,Shoot_Heat_Data.bullet_num);
 
      vTaskDelayUntil(&previousWakeTime,OVERALL_TASK_PERIOD);                              
  }
  /* USER CODE END Overall_Task */
}
/**
  * @brief		电机使能
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  如果电机未使能则将其使能           
*/
void Gimbal_Motor_Enable(void)
{
	static uint16_t cnt1;
	if(Yaw_Motor.Error!=1)
	{
		if(cnt1 < 500/OVERALL_TASK_PERIOD)
		{
			cnt1++;
		}
		else
	    {
		   cnt1=0;
		   DM4310_Enable(&hcan2,YAW_MOTOR_CAN_ID);
	    }
	}
	else
	{
		Yaw_Motor.Error = 0;
	}
	///////////////////////////////////////////////////////////////////
	static uint16_t cnt2;
	if(Pitch_Motor.Error!=1)
	{
		if(cnt2 < 500/OVERALL_TASK_PERIOD)
		{
			cnt2++;
		}
		else
	    {
		   cnt2=0;
		   DM4310_Enable(&hcan1,PITCH_MOTOR_CAN_ID);
	    }
	}
	else
	{
		Pitch_Motor.Error = 0;
	}
}

/**
  * @brief		PID初始化
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention             
*/
void Gimbal_PID_Position_Init(void)
{ //PID_Improve_Param_Init(pid,                               out     iout   Kf       Kp   Ki      Kd)
	/* ---------------------初始化模式----------------------*/
	PID_Improve_Param_Init(&Gimbal_InitMode_Yaw_PID,          6.8,    0.2f,  15.5,    25,  0.01f,  0.5f);
    PID_Improve_Param_Init(&Gimbal_InitMode_Pitch_PID,        6.8,      0.2,   15.5,    18,  0.2f,   0.25f);
	/* ---------------------分离模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_SeparationMode_Yaw_PID,    6.8,    0.2f,  500.5,    35,  0.01f,  1.9f);
    PID_Improve_Param_Init(&Gimbal_SeparationMode_Pitch_PID,  6.8,     0.6f,   600.0f,  70,  4.2f,   6.0f);
	/* ---------------------跟随模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_FollowMode_Yaw_PID,        6.8,    0.35f,  600.0f,  35,  0.1f,  2.8f);
    PID_Improve_Param_Init(&Gimbal_FollowMode_Pitch_PID,      6.8,     0.6f,   600.0f,  70,  4.2f,   6.0f);
	/* ---------------------自瞄模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,        6.9,   0.2f,  2700.0f, 120,  0.02f,  5.5);
    PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,      6.9,     1.4f, 1400.0f,  70,  4.2f,   6.0f);//50,  4.2f,   4.5);
}
/**
  * @brief		数据初始化
  * @param[in]	none
  * @retval		none
  * @attention  给一些数据赋予初始值             
*/
void Gimbal_Data_Init(void)
{
	//PID结构体指针指向初始化模式的
	//切换PID控制结构体为分离的
	pGimbal_Yaw_PID = &Gimbal_SeparationMode_Yaw_PID;
	pGimbal_Pitch_PID = &Gimbal_SeparationMode_Pitch_PID;
	//目标yaw,pitch为分离的
	pGimbal_Yaw_Target_Angle = &Gimbal_Target_Angle.separation_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.separation_pitch;
	//获取yaw,pitch为分离的
	pGimbal_Yaw_Target_Angle = &Gimbal_Get_Angle.separation_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Get_Angle.separation_pitch;
	//获取yaw,pitch角速度为分离的
	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_yaw_velocity;
	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_pitch_velocity;
	//目标角度指向正前方
	//pGimbal_Yaw_Target_Angle = 
	Gimbal_Target_Angle.separation_pitch=GIMBAL_PITCH_MIDDLE_ANGLE;
	Gimbal_Target_Angle.separation_yaw=GIMBAL_YAW_MIDDLE_ANGLE;
	//云台模式为初始化模式
	Gimbal_Mode_Change(INIT_MODE);
}

/**
  * @brief		数据更新
  * @param[in]	none
  * @retval		none
  * @attention               
*/
void Gimbal_Data_Update(void)
{
	//yaw,pitch角度
	Gimbal_Get_Angle.follow_yaw = Gimbal_IMU_Yaw;
	Gimbal_Get_Angle.follow_pitch = Gimbal_IMU_Pitch;
	
	Gimbal_Get_Angle.separation_yaw = Gimbal_Encoder_Yaw;
	Gimbal_Get_Angle.separation_pitch = Gimbal_Encoder_Pitch;
	
	
	//yaw,pitch角速度
	Gimbal_Get_Angle.follow_yaw_velocity = Gimbal_IMU_Yaw_Velocity;
	Gimbal_Get_Angle.follow_pitch_velocity = Gimbal_IMU_Pitch_Velocity;
	
	Gimbal_Get_Angle.separation_yaw_velocity = Gimbal_IMU_Yaw_Velocity;//由于编码器传回的速度经常精度比IMU测的低，所以这里还是用IMU测的
	Gimbal_Get_Angle.separation_pitch_velocity = Gimbal_IMU_Pitch_Velocity;//由于编码器传回的速度经常精度比IMU测的低，所以这里还是用IMU测的
	
	if(Gimbal_Mode_Get()!=FOLLOW_MODE&&Gimbal_Mode_Get()!=AUTO_AIM_SMALL_BUFF_MODE && Gimbal_Mode_Get()!=AUTO_AIM_BIG_BUFF_MODE && Gimbal_Mode_Get()!=AUTO_AIM_ARMOR_MODE)
	{
		//跟随角度
	 	Gimbal_Target_Angle.follow_yaw   = Gimbal_Get_Angle.follow_yaw;
        Gimbal_Target_Angle.follow_pitch = Gimbal_Get_Angle.follow_pitch;	
	}
	if(Gimbal_Mode_Get()!=SEPARATION_MODE && Gimbal_Mode_Get()!=INIT_MODE)
	{
		//分离角度
	 	Gimbal_Target_Angle.separation_yaw   = Gimbal_Get_Angle.separation_yaw;
        Gimbal_Target_Angle.separation_pitch = Gimbal_Get_Angle.separation_pitch;
	}
	//自瞄角度
	if(Gimbal_Mode_Get()==AUTO_AIM_SMALL_BUFF_MODE || Gimbal_Mode_Get()==AUTO_AIM_BIG_BUFF_MODE || Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)
	{
		if(minipc_rx.state_flag==1)//自瞄如果有识别到
		{
			//由于视觉发过来的yaw角度范围是-PI到PI，而自己跟的的目标yaw角度范围是-∞到∞，直接令目标角度等于视觉角度会转圈直到跟的yaw角度范围转到-PI到PI，视觉那边不处理这个问题，那就电控这边处理这个问题
			//把视觉发过来的yaw角度与上一次yaw的目标角度的差值diff限制到-PI到PI
			float diff = minipc_rx.yaw_vision_angle - Gimbal_Target_Angle.follow_yaw;
            while (diff > 3.14159265358979323846)  diff -= 2*3.14159265358979323846;
            while (diff < -3.14159265358979323846) diff += 2*3.14159265358979323846;
			Gimbal_Target_Angle.follow_yaw   += diff;
	        Gimbal_Target_Angle.follow_pitch =  minipc_rx.pitch_vision_angle;
		}
	}	
	//目标角度限制
	Gimbal_Target_Angle_Limit();
	
    //乘1000倍方便jscope观察
	Gimbal_Watch_Angle.target_yaw  =1000*(*pGimbal_Yaw_Target_Angle);
	Gimbal_Watch_Angle.target_pitch=1000*(*pGimbal_Pitch_Target_Angle);
	Gimbal_Watch_Angle.get_yaw     =1000*(*pGimbal_Yaw_Get_Angle);
	Gimbal_Watch_Angle.get_pitch   =1000*(*pGimbal_Pitch_Get_Angle);
	
}

/**
  * @brief		目标角度的限制
  * @param[in]	none
  * @retval		none
  * @attention  防止目标角度超过机械上限制的角度             
*/
void Gimbal_Target_Angle_Limit(void)
{	
	static float tmp1,tmp1last,tmp2,tmp2last,delta;
	//如果不是都等于0则进行yaw目标角度限位
	if(!(GIMBAL_YAW_LEFT_LIMIT_ANGLE==0 && GIMBAL_YAW_RIGHT_LIMIT_ANGLE==0))
	{		
		Gimbal_Target_Angle.separation_yaw = Limit_Range(Gimbal_Target_Angle.separation_yaw, GIMBAL_YAW_RIGHT_LIMIT_ANGLE,GIMBAL_YAW_LEFT_LIMIT_ANGLE);
		delta=Gimbal_Get_Angle.follow_yaw - Gimbal_Get_Angle.separation_yaw;
		tmp1last=tmp1;	
        if(Gimbal_Target_Angle.follow_yaw < GIMBAL_YAW_RIGHT_LIMIT_ANGLE + delta+0.05 || Gimbal_Target_Angle.follow_yaw > GIMBAL_YAW_LEFT_LIMIT_ANGLE + delta - 0.05)
		    tmp1=0.95f*tmp1last + 0.05f*delta;//防止在限制的角度边缘发生抖动
		else
			tmp1 = delta;	
		Gimbal_Target_Angle.follow_yaw  = Limit_Range(Gimbal_Target_Angle.follow_yaw ,GIMBAL_YAW_RIGHT_LIMIT_ANGLE+tmp1,GIMBAL_YAW_LEFT_LIMIT_ANGLE+tmp1);
	}
	//如果不是都等于0则进行pitch目标角度限位
	if(!(GIMBAL_PITCH_UP_LIMIT_ANGLE==0 && GIMBAL_PITCH_DOWN_LIMIT_ANGLE==0))
	{
		Gimbal_Target_Angle.separation_pitch = Limit_Range(Gimbal_Target_Angle.separation_pitch,GIMBAL_PITCH_UP_LIMIT_ANGLE,GIMBAL_PITCH_DOWN_LIMIT_ANGLE);
		delta = Gimbal_Get_Angle.follow_pitch-Gimbal_Get_Angle.separation_pitch;
		tmp2last=tmp2;	
		if(Gimbal_Target_Angle.follow_pitch < GIMBAL_PITCH_UP_LIMIT_ANGLE + delta+0.05 || Gimbal_Target_Angle.follow_pitch > GIMBAL_PITCH_DOWN_LIMIT_ANGLE + delta - 0.05)
		    tmp2=0.95f*tmp2last + 0.05f*delta;//防止在限制的角度边缘发生抖动
		else
			tmp2 = delta;	
		Gimbal_Target_Angle.follow_pitch  = Limit_Range(Gimbal_Target_Angle.follow_pitch ,GIMBAL_PITCH_UP_LIMIT_ANGLE+tmp2,GIMBAL_PITCH_DOWN_LIMIT_ANGLE+tmp2);
	}
}

