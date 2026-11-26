/*******************************************************************************
  文 件 名   : communication.h
  版 本 号   : V1.0
  生成日期   : 2026.11.27
  最近修改   :
  功能描述   : 机械臂与云台的板间通信（FDCAN3）
  函数列表   : Manipulator_Remote_Data_Get / Manipulator_Arm_Angle_Get
*******************************************************************************/
#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H
/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>
#include "fdcan.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
/* 板间通信走 FDCAN3：1/2 被关节电机占满，3 空闲。
   云台侧用 hcan2 发，两块板必须接在同一段物理总线上。 */
#define COMMUNICATION_HCAN  hfdcan3

#define REMOTE_DATA_ID  0x110		//云台 -> 机械臂：遥控数据（键盘位图 + 摇杆 + 拨杆）
#define CUSTOM_DATA_ID  0x140		//云台 -> 机械臂：6 个关节目标角

/* ------------- 0x110 第 7 字节：云台侧链路在线位图（云台生成、本板消费） -------------
 * 云台丢了遥控也照样发 0x110，所以判断链路要看 bit0，不能只看"收到 0x110"。
 * 位定义与云台 GIMBAL_FLAG_* 一字不差。 */
#define GIMBAL_FLAG_REMOTE_ONLINE   (1U << 0)	//遥控在线（DR16 或 VT13 任一有帧）
#define GIMBAL_FLAG_IMU_OK          (1U << 1)	//云台 IMU 正常
#define GIMBAL_FLAG_VISION_ONLINE   (1U << 2)	//视觉串口有帧
#define GIMBAL_FLAG_VT13_ONLINE     (1U << 3)	//图传链路有数据
#define GIMBAL_FLAG_RESERVED_MASK   0xF0U		//高 4 位保留，本板忽略

/* ------------- 0x140 关节角位流（与云台 Gimbal_Custom_Data_Send 对应） -------------
 * 第 i 个角度占 bit[10i..10i+9]，10 位补码，单位 0.01 rad，整体小端拆字节。
 * 只传 angle[0..5]，第 7 个（clamp）不走这条帧。 */
#define ARM_ANGLE_RX_NUM    6		//本帧携带的关节数
#define ARM_ANGLE_RX_BITS   10		//每个角度占的位数
#define ARM_ANGLE_RX_MASK   0x03FF	//10 位掩码
#define ARM_ANGLE_RX_SIGN   0x0200	//第 10 位，为 1 表示负数
#define ARM_ANGLE_RX_SCALE  100.0f	//0.01 rad / LSB

/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern uint8_t Gimbal_Status_Flags;			//0x110 第 7 字节原始位图
extern volatile uint32_t Gimbal_Rx_Time;	//最近一次收到云台广播的时间
extern uint32_t Gimbal_Rx_Ok_Cnt;			//成功解析的云台帧数

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Manipulator_Remote_Data_Get(uint8_t *data);	//CAN 中断，StdId == 0x110
void Manipulator_Arm_Angle_Get(uint8_t *data);		//CAN 中断，StdId == 0x140

#endif
