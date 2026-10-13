#include "Mode_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Arm_Control.h"

Control_Mode_Enum Control_Mode = DISABLE_MODE;

void Disable_Mode_Set(void);
void Custom_Mode_Set(void);
void Remote_Mode_Set(void);

/*------------------------------- 模式任务 -----------------------------------*/
void Mode_Task(void *argument)
{
	TickType_t previousWakeTime = xTaskGetTickCount();
	
	for(;;)
	{	
		switch(Control_Mode)
		{
			case DISABLE_MODE:
				Disable_Mode_Set();
				break;
			
			case CUSTOM_MODE:
				Custom_Mode_Set();
				break;
			
			case REMOTE_MODE:
				Remote_Mode_Set();
				break;
			
			default:
				break;
		}
		
		if(Motor_State != Ready)
			Disable_Mode_Set();
		
		vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOR);
	}
}

/*--------------------------------- 模式设置 ----------------------------------*/
static void switch_off_set(void)
{
	// 开关全部置OFF
	Switch.Yaw 	  = OFF;
	Switch.Pitch1 = OFF;
	Switch.Pitch2 = OFF;
	Switch.Pitch3 = OFF;
	Switch.Roll1  = OFF;
	Switch.Roll2  = OFF;
	Switch.Clamp  = OFF;
}
static void switch_on_set(void)
{
	Switch.Yaw 	  = ON;
	Switch.Pitch1 = ON;
	Switch.Pitch2 = ON;
	Switch.Pitch3 = ON;
	Switch.Roll1  = ON;
	Switch.Roll2  = ON;
	Switch.Clamp  = ON;
}

void Disable_Mode_Set(void)
{
	switch_off_set();
	Arm_Init_POSET();	// 将目标角度设为当前角度，防止使能后乱肘
}

void Custom_Mode_Set(void)
{
	switch_on_set();
	Custom_Mode_POSET(&Custom_Pack);
}

void Remote_Mode_Set(void)
{
	switch_on_set();
	Remote_Mode_POSET(&RC_Pos_Delta);
}
