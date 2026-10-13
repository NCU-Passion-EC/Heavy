#include "Remote_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_usart.h"
#include "remote_data.h"
#include "Mode_Task.h"
#include "Arm_Control.h"

#define ROCKER_SENSITIVITY	1.0f

void Remote_Control(void);

void Remote_Task(void *argument)
{
	BSP_USART_Init();
	TickType_t previousWakeTime = xTaskGetTickCount();
	
	for(;;)
	{
		Remote_Control();
		vTaskDelayUntil(&previousWakeTime, REMOTE_TASK_PERIOR);
	}
}

void Remote_Control(void)
{
	if(Remote_Pack.rc.s1 == SW_DOWN && Remote_Pack.rc.s1 == SW_DOWN)
		Control_Mode = DISABLE_MODE;
	else if(Remote_Pack.rc.s1 == SW_DOWN && Remote_Pack.rc.s2 == SW_MID)
	{
		RC_Pos_Delta.d_Yaw 	  = Remote_Pack.rc.std_ch0 * 0.001f * ROCKER_SENSITIVITY;
		RC_Pos_Delta.d_Pitch1 = Remote_Pack.rc.std_ch1 * 0.001f * ROCKER_SENSITIVITY;
		RC_Pos_Delta.d_Pitch2 = Remote_Pack.rc.std_ch2 * 0.001f * ROCKER_SENSITIVITY;
		RC_Pos_Delta.d_Pitch3 = Remote_Pack.rc.std_ch3 * 0.001f * ROCKER_SENSITIVITY;
		Control_Mode = REMOTE_MODE;
	}
	else if(Remote_Pack.rc.s1 == SW_MID && Remote_Pack.rc.s2 == SW_MID)
		Control_Mode = CUSTOM_MODE;
}
