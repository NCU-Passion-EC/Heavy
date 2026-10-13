#include "custom_data.h"

uint8_t Custom_Buffer[CUSTOM_RX_LEN];
Custom_Pack_t Custom_Pack;

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len);

void Custom_Conversion(Custom_Pack_t *pack, uint8_t *data)
{
	if(data[0] != 0xAA)	return;	// 帧头不匹配
	
	uint16_t crc_recv = (uint16_t)data[CUSTOM_RX_LEN - 2] | ((uint16_t)data[CUSTOM_RX_LEN - 1] << 8);
	uint16_t crc_calc = crc16_ccitt(data, CUSTOM_RX_LEN - 2);
	
	if(crc_recv != crc_calc) return;	// 校验不通过
	
	pack->Yaw_Pos 	 = (float)((int16_t)((data[3]  << 8) | data[2])) / 1000.0f;
	pack->Pitch1_Pos = (float)((int16_t)((data[5]  << 8) | data[4])) / 1000.0f;
	pack->Pitch2_Pos = (float)((int16_t)((data[7]  << 8) | data[6])) / 1000.0f;
	pack->Pitch3_Pos = (float)((int16_t)((data[9]  << 8) | data[8])) / 1000.0f;
	pack->Roll1_Pos  = (float)((int16_t)((data[11] << 8) | data[10])) / 1000.0f;
	pack->Roll2_Pos  = (float)((int16_t)((data[13] << 8) | data[12])) / 1000.0f;
	pack->Clamp_Pos  = (float)((int16_t)((data[15] << 8) | data[14])) / 1000.0f;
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
