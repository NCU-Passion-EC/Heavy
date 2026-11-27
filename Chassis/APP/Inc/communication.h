/*******************************************************************************
  文 件 名   : communication.h
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 2026-11-27
  最近修改   : 裁判系统数据改用公共仓 rm_referee_protocol，不再自建结构体
  功能描述   : 底盘与云台的板间通信（CAN）
*******************************************************************************/
#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H

/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>
#include "can.h"
/* 解析器缓冲大小 RM_PARSER_BUF_SIZE 在 CMakeLists.txt 里统一注入为 1024，
   不要在本头文件里再 define，否则结构体大小会因包含顺序不同而不一致。 */
#include "rm_referee_protocol.h"	//公共仓：裁判系统串口协议的全量实现

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
/* 板间通信总线。云台侧同名宏也是 hcan2，两块板必须在同一条总线上。
   该总线还挂着 yaw 电机反馈（0x013），互不干扰。 */
#define COMMUNICATION_HCAN  hcan2

/* 与云台 APP/Inc/communication.h 一一对应：改 ID、字段顺序或字节序必须两边同步。 */
#define REMOTE_DATA_ID   0x110      //云台 -> 底盘：遥控数据（键盘位图 + 摇杆 + 拨杆）
#define UI_DATA_ID       0x120      //云台 -> 底盘：云台发射状态
#define REFEREE_DATA_ID  0x130      //底盘 -> 云台：裁判系统摘要（本板发送）

/* 均为定长 8 字节，无长度字段、无帧内 CRC（CAN 自带 CRC 保护）。 */

#define REFEREE_TX_DIV 5   // 0x130 分频

/* ------------- 0x110 第 7 字节：云台侧链路在线位图（云台生成、本板消费） -------------
 * 云台丢了遥控也照样发 0x110，所以"收到 0x110"不等于"遥控还在"，必须看 bit0。
 * 位定义与云台 GIMBAL_FLAG_* 一字不差。
 */
#define GIMBAL_FLAG_REMOTE_ONLINE   (1U << 0)	//遥控在线（DR16 或 VT13 任一有帧）
#define GIMBAL_FLAG_IMU_OK          (1U << 1)	//云台 IMU 正常
#define GIMBAL_FLAG_VISION_ONLINE   (1U << 2)	//视觉串口有帧
#define GIMBAL_FLAG_VT13_ONLINE     (1U << 3)	//图传链路有数据
#define GIMBAL_FLAG_RESERVED_MASK   0xF0U		//高 4 位保留，本板忽略

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
/* 0x110 不建接收结构体，解出来直接写 Remote_Pack，底盘原有代码不用改。
   本帧只覆盖 ch2/ch3/键盘位图/mode_selection/switch_toggle；
   ch0/ch1、鼠标、s1/s2 不在帧内，保持本板 DR16 解出的值。 */

typedef struct
{
	uint8_t  gimbal_mode;		//与云台 mode_manager.h 枚举一致
	uint8_t  friction_on;		//摩擦轮开启
	uint16_t friction_speed;	//摩擦轮目标转速
	uint8_t  autoaim_recog;		//视觉识别到目标
	uint8_t  autoaim_fire;		//视觉给的开火许可
	uint16_t bullet_num;		//剩余弹量
} Gimbal_Info_t;

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
/* 裁判系统直接用公共仓的 RM_Referee_Ctx_t，不另建结构体。
   常用字段（小端）：robot_status.robot_level / current_HP / shooter_barrel_cooling_value
   / shooter_barrel_heat_limit，power_heat_data.buffer_energy / shooter_17mm_barrel_heat，
   shoot_data.initial_speed。新鲜度用 RM_Referee_Is_Fresh(&Referee_Ctx.ref, cmd, tick, ms)。 */
extern RM_Referee_Ctx_t Referee_Ctx;		//解析上下文 + 全量数据快照

extern Gimbal_Info_t Gimbal_Info;			//0x120 解出的云台状态
extern uint8_t Gimbal_Status_Flags;			//0x110 第 7 字节原始位图
extern volatile uint32_t Gimbal_Rx_Time;	//最近一次收到云台广播的时间
extern uint32_t Gimbal_Rx_Ok_Cnt;			//成功解析的云台帧数

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Chassis_Comm_Init(void);											//上电初始化一次
void Chassis_Referee_Data_Update(const uint8_t *data, uint16_t len);	//串口回调里喂数据
void Chassis_Remote_Data_Get(uint8_t *data);							//CAN 中断，StdId == 0x110
void Chassis_Gimbal_Info_Get(uint8_t *data);							//CAN 中断，StdId == 0x120
void Chassis_Referee_Data_Send(void);									//任务里周期发给云台 0x130

#endif
