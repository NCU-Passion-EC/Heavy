#include "APP_Tasks.h"
#include "FreeRTOS.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "task.h"
#include "imu.h"
#include "motor_config.h"
#include "motor_control.h"
#include "mode_manager.h"
#include "monitor.h"

void IMU_Task(void *argument)
{
    //IMU初始化失败时延时重试，避免在最高优先级任务里死等导致其他任务饿死
    while(IMU_Init() != 0)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        IMU_Process();
        vTaskDelayUntil(&previousWakeTime, IMU_TASK_PERIOD);
    }
}

void Mode_Task(void *argument)
{
    Motor_Config_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Config_Update();
        Mode_Manager();
        vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
    }
}

void Control_Task(void *argument)
{
    BSP_CAN_Init();
    BSP_USART_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Control();
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

// void Remote_Task(void *argument)
// {
//     TickType_t previousWakeTime = xTaskGetTickCount();
//     for(;;)
//     {
//         vTaskDelayUntil(&previousWakeTime, REMOTE_TASK_PERIOD);
//     }
// }

void Monitor_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Monitor();
        vTaskDelayUntil(&previousWakeTime, MONITOR_TASK_PERIOD);
    }
}
