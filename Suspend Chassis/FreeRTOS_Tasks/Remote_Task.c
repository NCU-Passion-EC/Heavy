#include "Remote_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include "remote_data.h"
#include "Wheel_Control.h"
#include "Joint_Control.h"
#include "Mode_Task.h"

void RemoteControl_Process(void);

void Remote_Task(void *argument)
{
    // 初始化
    BSP_CAN_Init();     // CAN初始化
    BSP_USART_Init();   // 串口初始化
    vTaskDelay(500);
    TickType_t previousWakeTime = xTaskGetTickCount();

    for(;;)
    {
        RemoteControl_Process();    // 使用遥控器控制
        vTaskDelayUntil(&previousWakeTime, REMOTE_TASK_PERIOD);
    }
}

/**
 * @brief		遥控器运动控制，响应遥控信息进行模式切换
 * @param[out]	none
 * @param[in]	none
 * @retval		none
 * @attention  变量默认值是零，当使用新旧其中一个遥控器时，未使用的遥控器对应的那段代码就不会触发
 */
void RemoteControl_Process(void)
{
    // 旧遥控器
    if (Remote_Pack.rc.s1 == SW_MID && Remote_Pack.rc.s2 == SW_DOWN)
    {
        Chassis_Mode_Change(BALANCE_MODE);      // 平衡模式
    }
    else if (Remote_Pack.rc.s1 == SW_MID && Remote_Pack.rc.s2 == SW_MID)
    {
		Chassis_Mode_Change(HAdjust_MODE);      // 高度调节模式
		Remote_Data_Get(Remote_Pack.rc.std_ch3);
    }
    else if (Remote_Pack.rc.s1 == SW_MID && Remote_Pack.rc.s2 == SW_UP)
    {
        Chassis_Mode_Change(StepCLB_Mode);      // 上台阶模式
    }
    else if (Remote_Pack.rc.s1 == SW_DOWN && Remote_Pack.rc.s2 == SW_MID)
    {
        Chassis_Mode_Change(TwistFB_MODE);      // 扭腰/平衡模式
    }

    if (Remote_Pack.rc.s1 != 0)
    {
        Chassis_Speed.Vx_set = Remote_Pack.rc.std_ch0 * 3600.0f;  // 横向速度
        Chassis_Speed.Vy_set = Remote_Pack.rc.std_ch1 * 6000.0f;  // 纵向速度
        Chassis_Speed.Wz_set = Remote_Pack.rc.std_ch2 * 5000.0f;  // 旋转速度
    }
}
