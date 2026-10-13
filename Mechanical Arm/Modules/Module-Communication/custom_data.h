#ifndef __CUSTOM_CONTROLLER_H
#define __CUSTOM_CONTROLLER_H

#include "usart.h"

#define CUSTOM_HUART	huart8
#define CUSTOM_RX_LEN	18
// 帧格式 header | seq | payload | crc

typedef struct
{
	float Yaw_Pos;
	float Pitch1_Pos;
	float Pitch2_Pos;
	float Pitch3_Pos;
	float Roll1_Pos;
	float Roll2_Pos;
	float Clamp_Pos;
} Custom_Pack_t;	// 用来存自定义控制器各个电机的角度

extern uint8_t Custom_Buffer[CUSTOM_RX_LEN];
extern Custom_Pack_t Custom_Pack;

void Custom_Conversion(Custom_Pack_t *pack, uint8_t *data);

#endif
