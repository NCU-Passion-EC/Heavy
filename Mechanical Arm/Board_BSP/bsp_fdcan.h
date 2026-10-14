#ifndef __BSP_FDCAN_H
#define __BSP_FDCAN_H

#include "main.h"
#include "fdcan.h"

typedef struct {
	
	FDCAN_HandleTypeDef     *hcan;
    FDCAN_TxHeaderTypeDef  Header;
    uint8_t				  Data[8];
	
}FDCAN_TxFrame_TypeDef;

typedef struct {
	
	FDCAN_HandleTypeDef     *hcan;
    FDCAN_RxHeaderTypeDef  Header;
    uint8_t 			  Data[8];
	
} FDCAN_RxFrame_TypeDef;

extern FDCAN_TxFrame_TypeDef FDCAN1_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN2_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN3_TxFrame;
  
extern FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;          //FDCAN1接收帧
extern FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;          //FDCAN2接收帧 
extern FDCAN_RxFrame_TypeDef FDCAN3_RxFrame;          //FDCAN3接收帧

void BSP_FDCAN_Init(void);	 

#endif