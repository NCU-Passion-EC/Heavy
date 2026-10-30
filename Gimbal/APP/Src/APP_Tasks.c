#include "APP_Tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "imu.h"

void IMU_Task(void *argument)
{
    IMU_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        IMU_Process();
        vTaskDelayUntil(&previousWakeTime, IMU_TASK_PERIOD);
    }
}

void Mode_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
    }
}

void Control_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

void Remote_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        vTaskDelayUntil(&previousWakeTime, REMOTE_TASK_PERIOD);
    }
}

void Monitor_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        vTaskDelayUntil(&previousWakeTime, MONITOR_TASK_PERIOD);
    }
}
