#include "Control_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Joint_Control.h"
#include "Wheel_Control.h"

void Control_Task(void *argument)
{
    // 初始化
    Wheel_Motor_PID_Init(); // 轮毂电机PID初始化
    Joint_Motor_PID_Init(); // 关节电机PID初始化
    Joint_Motor_Enable();   // 关节电机使能
    vTaskDelay(1000);
//    Balance_Pos_Init();     // 关节电机位置初始化   刚上电最后一个腿会抽搐，感觉不像是目标值的问题，可能是CAN阻塞
//    Joint_Motor_Zero_Position();  // 设置零位
//    vTaskDelay(500);
    TickType_t previousWakeTime = xTaskGetTickCount();

    for(;;)
    {
		Joint_Motor_Enable();   //确保关节电机使能
		
        Wheel_Motor_Control();  // 轮毂电机控制（骗你的其实履带也在里面）
        Joint_Motor_Control();  // 关节电机控制
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}
