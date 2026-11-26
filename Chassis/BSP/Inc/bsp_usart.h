#ifndef __BSP_USART_H
#define __BSP_USART_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "remote_data.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DR16_HUART  huart1
/* 裁判系统串口：UART7，115200 8N1，接电源管理模块。
   帧以 0xA5 开头，长度可变（最长 309 字节），一次空闲中断可能收到半帧或好几帧，
   所以缓冲按"3 个最长帧"开，和解析器的 RM_PARSER_BUF_SIZE 保持一致。 */
#define REFEREE_HUART       huart7
#define REFEREE_RX_BUF_LEN  1024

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

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Remote_Pack_t  Remote_Pack;
extern volatile uint32_t Remote_Update_Time;   //最近一次收到遥控数据的时间，用于断联检测
extern volatile uint32_t Remote_Rx_Err_Cnt;    //DR16长度异常/噪声帧计数，正常应保持为0，调试器里观察

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_USART_Init(void);
void Remote_Input_Scale_Update(void);
float Remote_Input_Get_Scale(void);

uint8_t DMA_USART_Tx_Is_Busy(void);
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, uint8_t *buffer, uint32_t size);

#endif
