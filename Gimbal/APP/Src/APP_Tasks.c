#include "APP_Tasks.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "imu.h"
#include "motor_control.h"
#include "mode_manager.h"
#include "monitor.h"

void IMU_Task(void *argument)
{
    IMU_Init(); // IMU初始化
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        IMU_Process();  // IMU处理，包括IMU数据更新和姿态解算
        vTaskDelayUntil(&previousWakeTime, IMU_TASK_PERIOD);
    }
}

void Mode_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Mode_Manager();         // 模式管理，模式切换以及对各模式的标志位进行处理
        vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
    }
}

void Control_Task(void *argument)
{
    BSP_CAN_Init();     // CAN外设初始化
    BSP_USART_Init();   // 串口外设初始化
    Motor_Config_Init();    // 电机配置初始化，包括PID和目标值
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Motor_Config_Update();  // 电机配置更新，包括PID和目标值
        Motor_Control();    // 电机控制，进行PID计算和发送控制帧
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

void Monitor_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Monitor();  // 各种状态监测
        vTaskDelayUntil(&previousWakeTime, MONITOR_TASK_PERIOD);
    }
}
