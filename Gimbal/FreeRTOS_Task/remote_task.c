/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : remote_task.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   : 
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "remote_task.h"
#include "bsp_usart.h"
#include "overall_task.h"
#include "shoot_task.h"
#include "auto_aim.h"
#include "motor_def.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/
void Remote_Control(void);
void Shoot_Control(void);
void MouseKey_Control(void);
/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		遥控任务
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  none      
*/
void Remote_Task(void *argument)
{
  /* USER CODE BEGIN Remote_Task */
 	TickType_t previousWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  if(Remote_Pack.rc.s1 == SW_DOWN)//
	  {
		  Remote_Control();
		  Shoot_Mode_Change(STOP_FIRE_MODE);
	  }
	  else if(Remote_Pack.rc.s1 == SW_MID)
	  {
		  Shoot_Control();
	  }
	  else if(Remote_Pack.rc.s1 == SW_UP)
	  {		
		  Shoot_Mode_Change(SINGLE_FIRE_MODE);
		  MouseKey_Control();		 
	  }
      vTaskDelayUntil(&previousWakeTime,REMOTE_TASK_PERIOD);                    
  }
  /* USER CODE END Remote_Task */
}


void Remote_Control(void)
{
	  //停止射击
      Shoot_Mode_Change(STOP_FIRE_MODE);
	  if(Remote_Pack.rc.s2 == SW_DOWN)
	  {
		  Gimbal_Mode_Change(SEPARATION_MODE);
		  *pGimbal_Yaw_Target_Angle   -= Remote_Pack.rc.std_ch2*0.001*REMOTE_TASK_PERIOD*6.28;
	      *pGimbal_Pitch_Target_Angle -= Remote_Pack.rc.std_ch3*0.001*REMOTE_TASK_PERIOD*4.28;		
	  }
	  else if(Remote_Pack.rc.s2 == SW_MID)
	  {
		  Gimbal_Mode_Change(FOLLOW_MODE);	//AUTO_AIM_ARMOR_MODE
		  if(minipc_rx.state_flag==0)//如果没有识别到就可以遥控控制角度
		  {
			*pGimbal_Yaw_Target_Angle   -= Remote_Pack.rc.std_ch2*0.001*REMOTE_TASK_PERIOD*6.28;
			*pGimbal_Pitch_Target_Angle -= Remote_Pack.rc.std_ch3*0.001*REMOTE_TASK_PERIOD*4.28;
		  }
	  }
	  else if(Remote_Pack.rc.s2 == SW_UP)
	  {	  
          Gimbal_Mode_Change(FOLLOW_MODE);	//FOLLOW_MODE
		  *pGimbal_Yaw_Target_Angle   -= Remote_Pack.rc.std_ch2*0.001*REMOTE_TASK_PERIOD*6.28;
	      *pGimbal_Pitch_Target_Angle -= Remote_Pack.rc.std_ch3*0.001*REMOTE_TASK_PERIOD*4.28;
	  }
}

void Shoot_Control(void)
{
	static uint8_t trigger_button_last =0;
	if(Remote_Pack.rc.s2 == SW_DOWN)
	{
		Shoot_Mode_Change(STOP_FIRE_MODE);
	}
	else if(Remote_Pack.rc.s2 == SW_MID)
	{
		Shoot_Mode_Change(SINGLE_FIRE_MODE);
		Friction_Flag = ON;
		Fire_Remote_Flag=OFF;
	}
	else if(Remote_Pack.rc.s2 == SW_UP)
	{
		Shoot_Mode_Change(SINGLE_FIRE_MODE);
		Friction_Flag = ON;
		if(Remote_Pack.rc.trigger_button==1 && trigger_button_last==0)	// 按一次扳机开一次火
			Fire_Remote_Flag=ON;
		trigger_button_last = Remote_Pack.rc.trigger_button;
	}
	
	*pGimbal_Yaw_Target_Angle-=Remote_Pack.rc.std_ch2*0.001*REMOTE_TASK_PERIOD*6.28;
	*pGimbal_Pitch_Target_Angle-=Remote_Pack.rc.std_ch3*0.001*REMOTE_TASK_PERIOD*3.28;
}
/***************************************************************************************
**
	*	@brief	MouseKey_Control
	*	@param
	*	@supplement	对键鼠的数据进行处理
	*	@retval	
****************************************************************************************/
static uint8_t fri_cnt;
void MouseKey_Control(void)
{
	if(!fri_cnt)
	{
		Friction_Flag = ON;
		fri_cnt++;
	}
	/***********************************************************运动模式********************************************************************/
	if(Remote_Pack.mouse.new_press_f) 		//F键 跟随
	{   
		  PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,        6.9,   0.2f,  2700.0f, 120,  0.02f,  5.5);
		Gimbal_Mode_Change(FOLLOW_MODE);
	}	
	if(!Remote_Pack.mouse.new_press_ctrl && Remote_Pack.mouse.new_press_g) 		//G键 初始化，让找云台自动找到正前方
	{   
		Yaw_Motor.cnt=0;
		Gimbal_Mode_Change(INIT_MODE);
	}		
	if(Remote_Pack.mouse.new_press_x)
	{  
		Gimbal_Mode_Change(FOLLOW_MODE);
	}																														
    if(Remote_Pack.mouse.new_press_r)	//r键 分离
	{  
		Gimbal_Mode_Change(SEPARATION_MODE);
	}	
	if(Remote_Pack.mouse.new_press_b)	//B键 停止模式
	{  
		Gimbal_Mode_Change(STOP_MODE);
		Shoot_Mode_Change(STOP_FIRE_MODE);
	}	
    if(Remote_Pack.mouse.new_press_b && Remote_Pack.mouse.new_press_ctrl)//ctrl + B 重启
	{
		vTaskDelay(1000);
		HAL_NVIC_SystemReset();
		return;
	}
	if(Remote_Pack.mouse.new_press_q)
	{
		Friction_Flag = OFF;
	}
	
	
	
	if(Remote_Pack.mouse.new_press_c)	//C键  小陀螺模式
	{    
		  PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,        6.9,   2.2f,  2700.0f, 120,  0.02f,  5.5);
		//rotation_flag=1;
		//防止小陀螺的静差
		Gimbal_Mode_Change(FOLLOW_MODE); 
	}
	if(Remote_Pack.mouse.new_press_z)	//Z键  开摩擦轮3508			
	{
		Friction_Flag = ON;
	}
	if(Remote_Pack.mouse.new_press_ctrl && Remote_Pack.mouse.new_press_z)//CTRL+Z键  关摩擦轮3508
	{
		Friction_Flag = OFF;
	}
	
	//摩擦轮转速通过鼠标滚轮调节
	
	Friction_Target_Speed_User += Remote_Pack.mouse.z/100;
	Friction_Target_Speed_User = Limit_Range(Friction_Target_Speed_User,FRICTION_SPEED_DEFAULT-500,FRICTION_SPEED_DEFAULT+500);//限幅

	
	//右键按住开启自瞄,松开关闭
	if(Remote_Pack.mouse.press_r)
	{
		Gimbal_Mode_Change(AUTO_AIM_ARMOR_MODE);
	}
	else
	{
		if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)
		{
			if(Gimbal_Mode_Last_Get()==SEPARATION_MODE)
				Gimbal_Mode_Change(SEPARATION_MODE);
			else			
				Gimbal_Mode_Change(FOLLOW_MODE);
		}
	}
	//左键按住开启射击,松开关闭
	if(Remote_Pack.mouse.press_l)
	{
		
		Friction_Flag    = ON;
		Fire_Remote_Flag = ON;
	}
	else
	{
		Fire_Remote_Flag = OFF;
	}
    //云台目标角度在自瞄未识别到才可以修改
	if(!(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE && minipc_rx.state_flag==1))
	{
		if(Gimbal_Mode_Get() == SEPARATION_MODE)
		{
			*pGimbal_Yaw_Target_Angle   -= Remote_Pack.mouse.x / 2500.0f;
			*pGimbal_Pitch_Target_Angle -= Remote_Pack.mouse.y / 2500.0f;
			if(Remote_Pack.mouse.new_press_w)
				*pGimbal_Pitch_Target_Angle -= 0.00005;
			if(Remote_Pack.mouse.new_press_s)
				*pGimbal_Pitch_Target_Angle += 0.00005;
			if(Remote_Pack.mouse.new_press_a)
				*pGimbal_Yaw_Target_Angle += 0.00005;
			if(Remote_Pack.mouse.new_press_d)
				*pGimbal_Yaw_Target_Angle -= 0.00005;
		}
		else
		{
			*pGimbal_Yaw_Target_Angle   -= Remote_Pack.mouse.x/ 2500.0f;	
			*pGimbal_Pitch_Target_Angle -= Remote_Pack.mouse.y / 2500.0f;
		}
	}
}

