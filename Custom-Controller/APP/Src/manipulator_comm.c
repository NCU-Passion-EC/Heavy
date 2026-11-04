#include "manipulator_comm.h"
#include "bsp_usart.h"
#include "motor_config.h"

uint8_t Arm_Rx_Buffer[ARM_RX_LEN];
uint8_t Arm_Tx_Buffer[ARM_TX_LEN];
Arm_Pack_t	Arm_Pack;
float Clamp_Pos_Delta;
uint8_t Arm_Tx_Seq;	// 发送帧序号，每发一帧加一

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len);

void Arm_Conversion(uint8_t* Data, Arm_Pack_t* Pack)
{
	
}

void Custom_Paking(uint8_t *data, uint8_t seq)
{
	data[0] = 0xAA;
	data[1] = seq;
	data[2] = (uint8_t)((int16_t)(Yaw_Motor.total_angle_rad * 1000.0f));	// yaw
	data[3] = (uint8_t)(((int16_t)(Yaw_Motor.total_angle_rad * 1000.0f)) >> 8);
	
	data[4] = (uint8_t)((int16_t)(Pitch1_Motor.output_total_angle_rad * 1000.0f));	// pitch1
	data[5] = (uint8_t)(((int16_t)(Pitch1_Motor.output_total_angle_rad * 1000.0f)) >> 8);
	
	data[6] = (uint8_t)((int16_t)(Pitch2_Motor.output_total_angle_rad * 1000.0f));	// pitch2
	data[7] = (uint8_t)(((int16_t)(Pitch2_Motor.output_total_angle_rad * 1000.0f)) >> 8);
	
	data[8] = (uint8_t)((int16_t)(Pitch3_Motor.output_total_angle_rad * 1000.0f));	// pitch3
	data[9] = (uint8_t)(((int16_t)(Pitch3_Motor.output_total_angle_rad * 1000.0f)) >> 8);
	
	data[10] = (uint8_t)((int16_t)(Roll1_Motor.total_angle_rad * 1000.0f));	// roll1
	data[11] = (uint8_t)(((int16_t)(Roll1_Motor.total_angle_rad * 1000.0f)) >> 8);
	
	data[12] = (uint8_t)((int16_t)(Roll2_Motor.total_angle_rad * 1000.0f));	// roll2
	data[13] = (uint8_t)(((int16_t)(Roll2_Motor.total_angle_rad * 1000.0f)) >> 8);
	
	data[14] = (uint8_t)((int16_t)(Clamp_Pos_Delta * 1000.0f));	// 夹爪
	data[15] = (uint8_t)(((int16_t)(Clamp_Pos_Delta * 1000.0f)) >> 8);
	
	uint16_t crc = crc16_ccitt(data, ARM_TX_LEN - 2);
	data[ARM_TX_LEN - 2] = (uint8_t)crc;
	data[ARM_TX_LEN - 1] = (uint8_t)(crc >> 8);
}

/* 打包并通过DMA发出一帧数据 */
void Arm_Send_Data(void)
{
	Custom_Paking(Arm_Tx_Buffer, Arm_Tx_Seq);
	Arm_Tx_Seq++;	// 序号累加
	DMA_USART_Tx_Data(&ARM_HUART, Arm_Tx_Buffer, ARM_TX_LEN);
}

/* CRC校验 */
static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
	uint16_t crc = 0xFFFF;
	uint8_t i;
	
	while(len--)
	{
		crc ^= (uint16_t)(*data++) << 8;
		for(i=0; i<8; i++)
		{
			if(crc & 0x8000)
				crc = (crc << 1) ^ 0x1021;
			else
				crc = (crc << 1);
		}
	}
	return crc;
}

void Clamp_Target_Get(int32_t cnt, uint16_t limit)
{
	Clamp_Pos_Delta = (float)cnt / (float)limit * 6.2831853f;
}
