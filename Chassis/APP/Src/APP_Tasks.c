#include "APP_Tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "mode_manager.h"
#include "motor_control.h"

/*------------------------- 控制任务 ---------------------------*/
void Control_Task(void *argument)
{
    BSP_CAN_Init();     // CAN初始化
    BSP_USART_Init();   // 串口初始化
    Motor_Config_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Config_Update();
        Motor_Control();
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

/*------------------------- 模式任务 ---------------------------*/
void Mode_Task(void *argument)
{
	TickType_t previousWakeTime = xTaskGetTickCount();
	for(;;)
	{
        Mode_Manager();
		vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
	}
}
