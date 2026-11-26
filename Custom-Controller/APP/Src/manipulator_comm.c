#include "manipulator_comm.h"
#include "bsp_usart.h"
#include "motor_config.h"
#include <string.h>

RM_STATIC_ASSERT(sizeof(Arm_Custom_Data_t) == ARM_TX_DATA_LEN, "0x0311 数据段应为 60 字节");

uint8_t Arm_Rx_Buffer[ARM_RX_LEN];
uint8_t Arm_Tx_Buffer[ARM_TX_LEN];
Arm_Custom_Data_t Arm_Tx_Data;
Arm_Pack_t	Arm_Pack;
float Clamp_Pos_Delta;
uint8_t Arm_Tx_Seq;	// 发送帧序号，每发一帧加一
static uint32_t Arm_Tx_Last_Tick;	// 上次发送时刻，用于 50Hz 限频

static void Arm_Rx_Frame_Handler(void *user, uint16_t cmd_id, const uint8_t *data, uint16_t data_len);

void Arm_Comm_Init(void)
{
	memset(&Arm_Pack, 0, sizeof(Arm_Pack));
	RM_Parser_Init(&Arm_Pack.parser);
	memset(&Arm_Tx_Data, 0, sizeof(Arm_Tx_Data));
	Arm_Tx_Seq = 0;
	Arm_Tx_Last_Tick = 0;
}

/* 接收：把一包串口数据丢给协议解析器，自动拼帧、CRC8/CRC16 校验 */
void Arm_Conversion(uint8_t* Data, uint16_t Len, Arm_Pack_t* Pack)
{
	RM_Parser_Push(&Pack->parser, Data, Len, Arm_Rx_Frame_Handler, Pack);
}

/* 只收 0x0310（机器人 -> 自定义终端），其余命令码忽略 */
static void Arm_Rx_Frame_Handler(void *user, uint16_t cmd_id, const uint8_t *data, uint16_t data_len)
{
	Arm_Pack_t *pack = (Arm_Pack_t *)user;

	if(cmd_id != RM_CMD_ROBOT_CUSTOM_DATA) return;

	memset(pack->data, 0, sizeof(pack->data));	// 清掉上一帧的残留
	pack->data_len = (data_len > sizeof(pack->data)) ? sizeof(pack->data) : data_len;
	memcpy(pack->data, data, pack->data_len);
	pack->frame_cnt++;
}

/* 组装 0x0311 整帧：帧头 CRC8、命令码、60B 数据段、帧尾 CRC16 由 RM_Frame_Pack 完成 */
uint16_t Custom_Paking(uint8_t *data, uint8_t seq)
{
	Arm_Tx_Data.angle[0] = Yaw_Motor.total_angle_rad;			// yaw
	Arm_Tx_Data.angle[1] = Pitch1_Motor.output_total_angle_rad;	// pitch1
	Arm_Tx_Data.angle[2] = Pitch2_Motor.output_total_angle_rad;	// pitch2
	Arm_Tx_Data.angle[3] = Pitch3_Motor.output_total_angle_rad;	// pitch3
	Arm_Tx_Data.angle[4] = Roll1_Motor.total_angle_rad;			// roll1
	Arm_Tx_Data.angle[5] = Roll2_Motor.total_angle_rad;			// roll2
	Arm_Tx_Data.angle[6] = 0;									// 预留位
	// Arm_Tx_Data.angle[6] = Clamp_Pos_Delta;						// 夹爪改用键盘控制

	return RM_Frame_Pack(data, ARM_TX_LEN, RM_CMD_CUSTOM_CONTROL,
	                     &Arm_Tx_Data, ARM_TX_DATA_LEN, seq);
}

/* 打包并通过DMA发出一帧数据 */
void Arm_Send_Data(void)
{
	uint32_t now = HAL_GetTick();
	uint16_t len;

	if((now - Arm_Tx_Last_Tick) < ARM_TX_PERIOD_MS) return;	// 0x0311 限频 50Hz
	if(DMA_USART_Tx_Is_Busy()) return;							// 上一帧没发完，别改发送缓冲

	Arm_Tx_Last_Tick = now;
	len = Custom_Paking(Arm_Tx_Buffer, Arm_Tx_Seq++);
	if(len != 0)
		DMA_USART_Tx_Data(&ARM_HUART, Arm_Tx_Buffer, len);
}

void Clamp_Target_Get(int32_t cnt, uint16_t limit)
{
	Clamp_Pos_Delta = (float)cnt / (float)limit * 6.2831853f;
}
