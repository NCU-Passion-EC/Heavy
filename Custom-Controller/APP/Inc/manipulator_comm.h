#ifndef MANIPULATOR_COMM_H
#define MANIPULATOR_COMM_H

#include "usart.h"
#include "rm_referee_protocol.h"

#define ARM_HUART			huart8
#define ARM_RX_LEN			RM_PARSER_BUF_SIZE						// 接收缓冲，能装下最长一帧(309B)并留拼帧余量
#define ARM_TX_DATA_LEN		RM_CUSTOM_DATA_LEN						// 0x0311 数据段 60B
#define ARM_TX_LEN			(RM_MIN_FRAME_LEN + ARM_TX_DATA_LEN)	// 0x0311 整帧 69B
#define ARM_ANGLE_NUM		7
#define ARM_TX_PERIOD_MS	20U		// 0x0311 上限 75Hz，这里取 50Hz

/* 0x0311 数据段布局：前 28 字节 = 7 个 float32 小端，顺序与 Gimbal 侧 remote_data.c 一致
   自然布局刚好 60 字节，用静态断言保证；不套 packed，float 访问保持 4 字节对齐 */
typedef struct
{
	float angle[ARM_ANGLE_NUM];		// yaw / pitch1 / pitch2 / pitch3 / roll1 / roll2 / 预留位，单位 rad
	uint8_t reserved[ARM_TX_DATA_LEN - ARM_ANGLE_NUM * 4];
} Arm_Custom_Data_t;

/* 接收侧：协议解析器 + 0x0310（机器人 -> 自定义终端）下行数据 */
typedef struct
{
	RM_Parser_t parser;
	uint8_t data[RM_CUSTOM_DATA_2_LEN];
	uint16_t data_len;
	uint32_t frame_cnt;
} Arm_Pack_t;

extern uint8_t Arm_Rx_Buffer[ARM_RX_LEN];
extern uint8_t Arm_Tx_Buffer[ARM_TX_LEN];
extern Arm_Custom_Data_t Arm_Tx_Data;
extern Arm_Pack_t	Arm_Pack;
extern uint8_t Arm_Tx_Seq;
extern float   Clamp_Pos_Delta;   /* 夹爪关节角，由 Clamp_Target_Get() 换算；当前夹爪已改键盘控制，
                                    不再写入 0x0311 的 angle[6]，该位作为预留位固定发 0 */

void Arm_Comm_Init(void);
void Arm_Conversion(uint8_t* Data, uint16_t Len, Arm_Pack_t* Pack);
uint16_t Custom_Paking(uint8_t *data, uint8_t seq);
void Arm_Send_Data(void);
void Clamp_Target_Get(int32_t cnt, uint16_t limit);

#endif
