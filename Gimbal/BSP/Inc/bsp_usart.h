#ifndef __BSP_USART_H
#define __BSP_USART_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "remote_data.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define DR16_HUART  huart3
/* 启用图传链路新遥控器时, 再按实际接线打开并修改下面这一行 */
#define VT13_HUART  huart1
/* 遥控器断联判定时间，超过该时间没收到遥控数据则强制停机，单位ms
   实测图传链路偶尔有200~240ms的间隔，100ms会频繁触发停机，这里放宽到500ms */
#define REMOTE_TIMEOUT_TIME 500
/* 报给底盘的"在线"门限，单位ms。
   注意它和上面的 REMOTE_TIMEOUT_TIME 不是一回事：
     - 500ms 是本板自己"彻底断联、停机"的门限；
     - 100ms 是向外广播的"此刻遥控还在帧流里"的门限，要远小于底盘那边的总门限，
       否则底盘 500ms + 云台 500ms 会叠加成 1s 才停。
   VT13 帧间隔约 33ms、DR16 约 14ms，100ms 相当于丢了 3 帧 / 7 帧才认为不在线。 */
#define REMOTE_ONLINE_HOLD_MS     100
/* 报给底盘的"图传链路在线"门限，单位ms。
   0x0311 自定义控制器帧上限 75Hz、遥控帧 33ms 一帧，链路正常时远快于 100ms */
#define VT13_ONLINE_HOLD_MS       100
/* 遥控输入冻结门限，单位ms。
   200ms断流期间如果继续使用最后一帧的摇杆/鼠标量，云台会按最后的速度一直累加，
   表现为"跑过头再顿一下"。超过该时间没收到新帧就让输入按 REMOTE_INPUT_DECAY_STEP 衰减到0。
   正常帧间隔 VT13≈33ms、DR16≈14ms，取80ms约2.5个帧周期，不会误触发 */
#define REMOTE_INPUT_HOLD_MS      80
/* 断流时每个控制周期(2ms)的输入衰减量，1.0/0.05 = 20 个周期(40ms)衰减到0 */
#define REMOTE_INPUT_DECAY_STEP   0.05f
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Remote_Pack_t  Remote_Pack;
extern volatile uint32_t Remote_Update_Time;   //最近一次收到遥控数据的时间，用于断联检测
extern volatile uint32_t VT13_Rx_Time;         //最近一次收到图传链路数据的时间（不限于遥控帧）
extern volatile uint32_t Remote_Rx_Err_Cnt;    //DR16长度异常/噪声帧计数，正常应保持为0，调试器里观察

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void BSP_USART_Init(void);
void  Remote_Input_Scale_Update(void);         //每控制周期调用一次，维护遥控输入衰减系数
float Remote_Input_Get_Scale(void);            //0.0~1.0，1.0表示遥控数据新鲜

#endif
