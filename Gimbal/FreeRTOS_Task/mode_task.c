/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : 
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "mode_task.h"
#include "imu_task.h"
#include "overall_task.h"
#include "detection_task.h"
#include "auto_aim.h"
#include "motor_def.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Switch_Var_t Switch_Var;

/* 内部变量 ------------------------------------------------------------------*/
//云台当前模式，上一次的云台模式,上上一次的云台模式（除了一开始二者都是STOP_MODE外，其他时候二者一定不同）,修改和获取云台模式都通过函数来间接实现，这样可以防止自己有时候犯蠢直接修改变量而导致上一次的云台模式获取出错
static uint8_t Gimbal_Mode,Gimbal_Mode_Last,Gimbal_Mode_LLast;
 
/* 内部函数原型声明 ----------------------------------------------------------*/
void Gimbal_StopMode_Set(void);
void Gimbal_InitMode_Set(void);
void Gimbal_SeparationMode_Set(void);
void Gimbal_FollowMode_Set(void);
void Gimbal_AutoAimMode_Set(void);

void Shoot_Motor_Switch(uint8_t Friction_Motor_Switch,uint8_t Dial_Motor_Switch);
void Move_Motor_Switch(uint8_t Yaw_Motor_Switch,uint8_t Pitch_Motor_Switch);

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		模式任务
  * @param[in]	none
  * @retval		none
  * @attention  模式的自动切换逻辑
                
*/
void Mode_Task(void *argument)
{
  /* USER CODE BEGIN Mode_Task */
  TickType_t previousWakeTime = xTaskGetTickCount();
	
  /* Infinite loop */
  for(;;)
  {
	  switch(Gimbal_Mode_Get())
	  {
		  case STOP_MODE://停止模式
			  Gimbal_StopMode_Set();
		  break;
		  case INIT_MODE://初始化模式
			  Gimbal_InitMode_Set();
		  break;
		  case SEPARATION_MODE://分离模式
			  Gimbal_SeparationMode_Set();
		  break;
		  case FOLLOW_MODE://跟随模式
			  Gimbal_FollowMode_Set();
		  break;
		  case AUTO_AIM_ARMOR_MODE://自瞄打装甲板模式
			  Gimbal_AutoAimMode_Set();
		  break;
		  case AUTO_AIM_SMALL_BUFF_MODE://自瞄打小符模式
			  Gimbal_AutoAimMode_Set();
		  break;
		   case AUTO_AIM_BIG_BUFF_MODE://自瞄打大符模式
			  Gimbal_AutoAimMode_Set();
		  break;
	      default :
			  Gimbal_StopMode_Set();
		  break;
	  }
	  
      vTaskDelayUntil(&previousWakeTime,MODE_TASK_PERIOD);                           
  }
  /* USER CODE END Mode_Task */
}
/******************************************模式设置***************************************************/
/**
  * @brief		停止模式设置
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  none             
*/
void Gimbal_StopMode_Set(void)
{
	//开关
	Move_Motor_Switch(0,0);
	Shoot_Motor_Switch(0,0);
	//逻辑
//	if(Gimbal_Mode_Last == STOP_MODE)//只有在程序一开始运行时Gimbal_Mode_Last和Gimbal_Mode_才会同时为STOP_MODE
//	{
//		Gimbal_Mode_Change(INIT_MODE);
//	}

}

/**
  * @brief		初始化模式设置
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  none             
*/
void Gimbal_InitMode_Set(void)
{
	//用于超时退出的计数
	static uint32_t Init_Cnt=0;
	Init_Cnt++;
	//如果电机没有回应，即电机没上电或无法通信则一直不进行初始化并超时计数清零
	if(!Detection_Flag.Motor_Answer)
	{
		Init_Cnt=0;
		return;
	}
	//开关
	Move_Motor_Switch(1,1);
	Shoot_Motor_Switch(0,0);
	//逻辑
	if((Init_Cnt > 2500) || Detection_Flag.Gimbal_Init)//若计数值超过5000或到达初始化位置则直接强制切换到到分离模式，防止一直卡死在初始化
	{
		//Gimbal_Mode_Change(STOP_MODE);
		if(Gimbal_Mode_Last_Get()==FOLLOW_MODE)
			Gimbal_Mode_Change(FOLLOW_MODE);
		else
		    Gimbal_Mode_Change(SEPARATION_MODE);
		return;
	}
	
	//指向正前面
	Gimbal_Target_Angle.separation_pitch=GIMBAL_PITCH_MIDDLE_ANGLE;
	Gimbal_Target_Angle.separation_yaw  =GIMBAL_YAW_MIDDLE_ANGLE;
	//切换PID控制结构体
	pGimbal_Yaw_PID = &Gimbal_InitMode_Yaw_PID;
	pGimbal_Pitch_PID = &Gimbal_InitMode_Pitch_PID;
	//目标yaw,pitch为分离的
	pGimbal_Yaw_Target_Angle = &Gimbal_Target_Angle.separation_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.separation_pitch;
	//获取yaw,pitch为分离的
	pGimbal_Yaw_Get_Angle = &Gimbal_Get_Angle.separation_yaw;
	pGimbal_Pitch_Get_Angle= &Gimbal_Get_Angle.separation_pitch;
	//获取yaw,pitch角速度为分离的
	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_yaw_velocity;
	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_pitch_velocity;
}

/**
  * @brief		分离模式设置
  * @param[in]	none
  * @retval		none
  * @attention               
*/
void Gimbal_SeparationMode_Set(void)
{
	//开关
	Move_Motor_Switch(1,1);
	//
	//逻辑
	
	//切换PID控制结构体为分离的
	pGimbal_Yaw_PID = &Gimbal_SeparationMode_Yaw_PID;
	pGimbal_Pitch_PID = &Gimbal_SeparationMode_Pitch_PID;
	//目标yaw,pitch为分离的
	pGimbal_Yaw_Target_Angle = &Gimbal_Target_Angle.separation_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.separation_pitch;
	//获取yaw,pitch为分离的
	pGimbal_Yaw_Get_Angle = &Gimbal_Get_Angle.separation_yaw;
	pGimbal_Pitch_Get_Angle = &Gimbal_Get_Angle.separation_pitch;
	//获取yaw,pitch角速度为分离的
	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_yaw_velocity;
	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_pitch_velocity;
}

/**
  * @brief		跟随模式设置
  * @param[in]	none
  * @retval		none
  * @attention               
*/
void Gimbal_FollowMode_Set(void)
{
	//开关
	Move_Motor_Switch(1,1);
	//
	//逻辑
	
	//切换PID控制结构体
	pGimbal_Yaw_PID = &Gimbal_FollowMode_Yaw_PID;
	pGimbal_Pitch_PID = &Gimbal_FollowMode_Pitch_PID;
	//目标yaw,pitch为跟随的
	pGimbal_Yaw_Target_Angle = &Gimbal_Target_Angle.follow_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.follow_pitch;
	//获取yaw,pitch为跟随的
	pGimbal_Yaw_Get_Angle = &Gimbal_Get_Angle.follow_yaw;
	pGimbal_Pitch_Get_Angle = &Gimbal_Get_Angle.follow_pitch;
	//获取yaw,pitch角速度为跟随的
	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.follow_yaw_velocity;
	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.follow_pitch_velocity;
}

/**
  * @brief		自瞄模式设置(自瞄打装甲板，能量机关都用这个)
  * @param[in]	none
  * @retval		none
  * @attention               
*/
void Gimbal_AutoAimMode_Set(void)
{
	//开关
	Move_Motor_Switch(1,1);
	//
	//逻辑
	
	//切换PID控制结构体
	pGimbal_Yaw_PID = &Gimbal_AutoAimMode_Yaw_PID;
	pGimbal_Pitch_PID = &Gimbal_AutoAimMode_Pitch_PID;
	//目标yaw,pitch为跟随的
	pGimbal_Yaw_Target_Angle   = &Gimbal_Target_Angle.follow_yaw;
	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.follow_pitch;
	//获取yaw,pitch为跟随的
	pGimbal_Yaw_Get_Angle = &Gimbal_Get_Angle.follow_yaw;
	pGimbal_Pitch_Get_Angle = &Gimbal_Get_Angle.follow_pitch;
	//获取yaw,pitch角速度为跟随的
	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.follow_yaw_velocity;
	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.follow_pitch_velocity;
}
/********************************************云台模式修改与获取*****************************************************/
/**
  * @brief		 获取当前云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none             
*/
uint8_t Gimbal_Mode_Get(void)
{
	return Gimbal_Mode;
}

/**
  * @brief		 获取上次的云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none         
*/
uint8_t Gimbal_Mode_Last_Get(void)
{
	return Gimbal_Mode_Last;
}
/**
  * @brief		 获取上上次的云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none         
*/
uint8_t Gimbal_Mode_LLast_Get(void)
{
	return Gimbal_Mode_LLast;
}


/**
  * @brief		 清除云台各模式标志位
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none         
*/
void Gimbal_Mode_FLAG_Clear(void)
{
	
}
/**
  * @brief		 改变云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   选择云台模式时不能直接令 Gimbal_Mode = ***;
                 而是要通过本函数来选择，因为不同模式之间存在着不同的联系关系，并且需要记录切换成当前模式前的上一个模式
*/
void Gimbal_Mode_Change(uint8_t Mode)
{
//	if(Gimbal_Mode==INIT_MODE && Gimbal_Mode==STOP_MODE)//初始化模式时不允许修改模式
//		return;
	if(Gimbal_Mode != Mode)//若当前云台模式变化了则记录变化前一刻的模式
	{
		Gimbal_Mode_Last = Gimbal_Mode;  //给云台上一次模式赋值
		Gimbal_Mode_LLast = Gimbal_Mode_Last;
		
		Gimbal_Mode_FLAG_Clear();        //清除云台标志位
	}
	Gimbal_Mode = Mode;
}

/********************************************开关*****************************************************/

/**
  * @brief		  射击电机开关
  * @param[out]	  none
  * @param[in]	  Frition_Motor_Switch 摩擦轮电机开关 Dial_Motor_Switch 拨盘电机开关
  * @retval		  none	
  * @attention    开关变量 OFF/0为关 ON/1为开,关闭则发力矩/电流为0
*/
void Shoot_Motor_Switch(uint8_t Friction_Motor_Switch,uint8_t Dial_Motor_Switch)
{
	Switch_Var.Friction_Motor = Friction_Motor_Switch;
	Switch_Var.Dial_Motor = Dial_Motor_Switch;
}
/**
  * @brief		  运动电机开关
  * @param[out]	  none
  * @param[in]	  Yaw_Motor_Switch yaw轴电机开关   Pitch_Motor_Switch pitch轴电机开关
  * @retval		  none	
  * @attention    开关变量 OFF/0为关 ON/1为开,关闭则发力矩/电流为0
*/
void Move_Motor_Switch(uint8_t Yaw_Motor_Switch,uint8_t Pitch_Motor_Switch)
{
	Switch_Var.Yaw_Motor = Yaw_Motor_Switch;
	Switch_Var.Pitch_Motor = Pitch_Motor_Switch;
}
