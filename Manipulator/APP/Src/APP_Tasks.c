#include "APP_Tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_fdcan.h"
#include "bsp_usart.h"
#include "imu.h"
#include "motor_config.h"
#include "motor_control.h"
#include "mode_manager.h"

/*------------------------- 控制任务 ---------------------------*/
void IMU_Task(void *argument)
{
    vTaskSuspend(NULL); // 目前还用不到，先挂起
    IMU_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        IMU_Process();
        vTaskDelayUntil(&previousWakeTime, IMU_TASK_PERIOD);
    }
}

void Control_Task(void *argument)
{
    BSP_FDCAN_Init();
    BSP_USART_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Control();
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

void Mode_Task(void *argument)
{
    Motor_Config_Init();
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Config_Update();
        Mode_Manager();     // 模式管理：读手柄按键、切模式、更新电机开关
        vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
    }
}
