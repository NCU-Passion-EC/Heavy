#include "APP_Tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "bsp_key.h"
#include "bsp_encoder.h"
#include "mode_manager.h"
#include "motor_control.h"
#include "manipulator_comm.h"

/*------------------------- 控制任务 ---------------------------*/
void Control_Task(void *argument)
{
    BSP_CAN_Init();     // CAN初始化
    BSP_USART_Init();   // 串口初始化
	Motor_PID_Init();   // 电机PID初始化
	vTaskDelay(1000);    // 延时等待电机上电稳定
    TickType_t previousWakeTime = xTaskGetTickCount();

    for(;;)
    {
		Motor_Control();    // 电机控制
        BSP_CAN_Tx_Process();
        Arm_Send_Data();    // 0x0311 关节角度DMA发送，函数内部限频 50Hz
        vTaskDelayUntil(&previousWakeTime, CONTROL_TASK_PERIOD);
    }
}

/*------------------------- 模式任务 ---------------------------*/
void Mode_Task(void *argument)
{
    BSP_Key_Init();     // 按键初始化
    BSP_Encoder_Init(); // 编码器初始化
	TickType_t previousWakeTime = xTaskGetTickCount();
	
	for(;;)
	{
        BSP_Key_Scan(); // 固定周期扫描按键电平状态，10ms 
        Mode_Update();  // 模式更新
		
		vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
	}
}
