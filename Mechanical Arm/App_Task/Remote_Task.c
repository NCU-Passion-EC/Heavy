/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "Remote_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Remote_Data.h"
#include "Mode_Task.h"
#include "Joint_Control.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define PASSION 1.0f
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/
static void Remote_Control(void);
/* 函数主体部分 --------------------------------------------------------------*/
void Remote_Task(void *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    for(;;)
    {
        Remote_Control();
        vTaskDelayUntil(&xLastWakeTime, REMOTE_PERIOD);
    }
}

static void Remote_Control(void)
{
    if(Remote_Pack.rc.s1 == SW_DOWN && Remote_Pack.rc.s2 == SW_DOWN)
    {
        Arm_Status.Mode_Status = DEFAULT_MODE;
    }
    else if(Remote_Pack.rc.s1 == SW_MID && Remote_Pack.rc.s2 == SW_MID)
    {
        RC_Pos_Delta.d_Yaw     = Remote_Pack.rc.std_ch0 * 0.001f * PASSION;
        RC_Pos_Delta.d_Pitch1  = Remote_Pack.rc.std_ch1 * 0.001f * PASSION;
        RC_Pos_Delta.d_Roll1   = Remote_Pack.rc.std_ch2 * 0.001f * PASSION;
        RC_Pos_Delta.d_Pitch2  = Remote_Pack.rc.std_ch3 * 0.001f * PASSION;
        Arm_Status.Mode_Status = REMOTE_MODE;
    }
    else if(Remote_Pack.rc.s1 == SW_UP && Remote_Pack.rc.s2 == SW_UP)
    {

    }
}