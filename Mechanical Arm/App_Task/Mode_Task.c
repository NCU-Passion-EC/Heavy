/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "Mode_Task.h"
#include "bsp_spi.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_spi.h"
#include "Joint_Control.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
bool Motor_Status = false;

/* 内部函数原型声明 ----------------------------------------------------------*/
static void Default_Mode_Set(void);
static void Remote_Mode_Set(void);
/* 函数主体部分 --------------------------------------------------------------*/
void Mode_Task(void *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    for(;;)
    {
        switch(Arm_Status.Mode_Status)
        {
            case DEFAULT_MODE:
                Default_Mode_Set();
                break;
            
            case REMOTE_MODE:
                Remote_Mode_Set();
                break;
        }
        vTaskDelayUntil(&xLastWakeTime, MODE_PERIOD);
    }
}

static void Default_Mode_Set(void)
{
    Motor_Status = false;
    WS2812_Red();
}

static void Remote_Mode_Set(void)
{
    Motor_Status = true;
    WS2812_Green();
    Remote_Mode_SetTarget(&RC_Pos_Delta);
}

