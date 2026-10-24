#ifndef __BSP_ENCODER_H__
#define __BSP_ENCODER_H__

#include "stdint.h"

void BSP_Encoder_Init(void);
int32_t BSP_Encoder_GetTotal(void);   // 获取真实的累计值（无范围限制）
int16_t BSP_Encoder_GetDelta(void);   // 获取自上次调用以来的增量

#endif