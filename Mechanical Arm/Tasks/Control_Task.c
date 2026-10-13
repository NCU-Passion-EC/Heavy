#include "Control_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Arm_Control.h"
#include "bsp_can.h"

void Control_Task(void *argument)
{
	BSP_CAN_Init();
	Arm_Motor_PID_Init();
	Arm_Motor_Enable();
//	Arm_Motor_Zero_PosSet();
	vTaskDelay(1000);
	TickType_t previousWakeTime = xTaskGetTickCount();
	
	for(;;)
	{
		Arm_Motor_Enable();	//确保使能
		Arm_Motor_Control();
		vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOR);
	}
}
