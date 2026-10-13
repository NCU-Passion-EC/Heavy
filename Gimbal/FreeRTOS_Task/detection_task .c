/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : detection_task.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   : 检测任务
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "detection_task.h"
#include "imu_task.h"
#include "mode_task.h"
#include "DM4310.h"
#include "shoot_task.h"
#include "M3508.h"
#include "overall_task.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Detection_Flag_t Detection_Flag;
/* 内部变量 ------------------------------------------------------------------*/

#define abs(x) ((x)>0?(x):-(x))
/* 内部函数原型声明 ----------------------------------------------------------*/
uint8_t Dial_Stall_Detect(void);
/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		检测任务函数
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  none        
*/
void Detection_Task(void *argument)
{
  /* USER CODE BEGIN Detection_Task */
	   
  TickType_t previousWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  //电机是否应答
	  Detection_Flag.Motor_Answer = (Yaw_Motor.Error==1?1:0);
	  //电机是否使能
	  Detection_Flag.Motor_Enable   = (Yaw_Motor.Error==1?1:0);
	  //摩擦轮转速是否基本达到目标
	  Detection_Flag.Friction_Speed = (abs(Friction_Motor_L_Speed_PID.err[0])<200 && abs(Friction_Motor_R_Speed_PID.err[0])<200?1:0);
	  //拨盘是否堵转
	  Detection_Flag.Dial_Stall = Dial_Stall_Detect() ;
	  //云台是否到达初始化位置
	  Detection_Flag.Gimbal_Init = ( (fabs(Gimbal_Encoder_Yaw-GIMBAL_YAW_MIDDLE_ANGLE)<0.1f) && (fabs(Gimbal_Encoder_Pitch-GIMBAL_PITCH_MIDDLE_ANGLE)<0.1f)?1:0);
	  //摩擦轮电流是否比较大（用来判断是否有弹丸经过摩擦轮）
	  Detection_Flag.Friction_Current = (Friction_Motor_L.real_current>1000 && Friction_Motor_R.given_current>1000?1:0);
	  
      vTaskDelayUntil(&previousWakeTime,DETECTION_TASK_PERIOD);                              
  }
  /* USER CODE END Detection_Task */
}


/**
  * @brief		堵转检测任务函数
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  如果标志位已经置1了就不检测了，还认为是堵转，堵转标志位需要在其他地方手动清0       
*/
uint8_t Dial_Stall_Detect(void)
{
	static uint32_t cnt=0;
	
	//如果标志位已经置1了就不检测了，还认为是堵转，堵转标志位需要在其他地方手动清0
	if(Detection_Flag.Dial_Stall==1)
	{
		return 1;
	}
	//检测是否堵转计数
	if((Shoot_Mode_Get()== CONTINUOUS_FIRE_MODE || Shoot_Mode_Get() == SINGLE_FIRE_MODE ) \
		 && Dial_Motor_Get_Speed < 0.1 && (Dial_Motor.Tor > 5.8f)&& cnt<DIAL_STALL_TIME/DETECTION_TASK_PERIOD )
	{
		cnt+=2;
	}
	else 
	{
		if(cnt>0)
			cnt--;
	}
	//若计数大于一定值则清零计数并返回1
	if(cnt>=DIAL_STALL_TIME/DETECTION_TASK_PERIOD)
	{		
		cnt = 0;
		return 1;
	}
	else
		return  0;
}

