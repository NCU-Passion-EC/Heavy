#ifndef MANIPULATOR_COMM_H
#define MANIPULATOR_COMM_H

#include "usart.h"

#define ARM_HUART			huart8	
#define ARM_RX_LEN	18
#define ARM_TX_LEN	18

typedef struct
{
	
} Arm_Pack_t;

extern uint8_t Arm_Rx_Buffer[ARM_RX_LEN];
extern uint8_t Arm_Tx_Buffer[ARM_TX_LEN];
extern Arm_Pack_t	Arm_Pack;
extern uint8_t Arm_Tx_Seq;

void Arm_Conversion(uint8_t* Data, Arm_Pack_t* Pack);
void Custom_Paking(uint8_t *data, uint8_t seq);
void Arm_Send_Data(void);
void Clamp_Target_Get(int32_t cnt, uint16_t limit);

#endif
