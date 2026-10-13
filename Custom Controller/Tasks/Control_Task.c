#include "Control_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "Motor_Control.h"

void Control_Task(void *argument)
{
    BSP_CAN_Init();
	Motor_PID_Init();
	vTaskDelay(500);
    TickType_t previousWakeTime = xTaskGetTickCount();

    for(;;)
    {
		Motor_Control();
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}
