/*******************************************************************************
  文 件 名   : bsp_usart.h
  版 本 号   : V1.0
  生成日期   : 2026.11.5
  最近修改   :
  功能描述   : ESP32 转发器串口接收（USART1 + DMA + 空闲中断）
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

/* 遥控器断联判定时间，超过该时间没收到遥控数据则强制停机，单位ms
   实测图传链路偶尔有200~240ms的间隔，100ms会频繁触发停机，这里放宽到500ms */
#define REMOTE_TIMEOUT_TIME 500
/* 遥控输入冻结门限，单位ms。
   200ms断流期间如果继续使用最后一帧的摇杆/鼠标量，云台会按最后的速度一直累加，
   表现为"跑过头再顿一下"。超过该时间没收到新帧就让输入按 REMOTE_INPUT_DECAY_STEP 衰减到0。
   正常帧间隔 VT13≈33ms、DR16≈14ms，取80ms约2.5个帧周期，不会误触发 */
#define REMOTE_INPUT_HOLD_MS      80
/* 断流时每个控制周期(2ms)的输入衰减量，1.0/0.05 = 20 个周期(40ms)衰减到0 */
#define REMOTE_INPUT_DECAY_STEP   0.05f

/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern Remote_Pack_t Remote_Pack;
extern volatile uint32_t Remote_Update_Time;   //最近一次收到遥控数据的时间，用于断联检测

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void  BSP_USART_Init(void);
void  Remote_Input_Scale_Update(void);         //每控制周期调用一次，维护遥控输入衰减系数
float Remote_Input_Get_Scale(void);            //0.0~1.0，1.0表示遥控数据新鲜

#endif
