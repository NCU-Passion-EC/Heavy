/*******************************************************************************
  文 件 名   : bsp_usart.h
  版 本 号   : V1.0
  生成日期   : 2026.11.5
  最近修改   :
  功能描述   : ESP32 转发器串口接收（UART5 + DMA + 空闲中断）
  函数列表   : BSP_USART_Init
*******************************************************************************/
#ifndef __BSP_USART_H
#define __BSP_USART_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "esp32_receive.h"
#include "remote_data.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define ESP32_SBUS_HUART       huart5
#define ESP32_SBUS_RX_LEN      ESP32_FRAME_LEN   //DMA 接收缓冲 = 一整帧

#define ESP32_CUSTOM_HUART     huart7

/* 预留超时值（ms）。机械臂手柄断流只衰减增量输入，不自动切换到 STOP。 */
#define REMOTE_TIMEOUT_TIME 500
/* 手柄断流或连续收到坏帧时，保持最后一次有效在线输入 80ms，再逐周期衰减。 */
#define REMOTE_INPUT_HOLD_MS      80
/* 断流时每个控制周期(2ms)的输入衰减量，1.0/0.05 = 20 个周期(40ms)衰减到0 */
#define REMOTE_INPUT_DECAY_STEP   0.05f

/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern Remote_Pack_t Remote_Pack;
extern volatile uint32_t Remote_Update_Time;   //UART5 最近一次有效且在线的手柄帧时间

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void  BSP_USART_Init(void);
uint8_t Remote_Input_Is_Fresh(void);          //模式按键只在手柄在线且输入未过期时生效
void  Remote_Input_Scale_Update(void);         //每控制周期调用一次，维护遥控输入衰减系数
float Remote_Input_Get_Scale(void);            //0.0~1.0，1.0表示遥控数据新鲜

#endif
