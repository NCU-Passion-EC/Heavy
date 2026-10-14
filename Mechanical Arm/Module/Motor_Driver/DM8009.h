#ifndef __DM8009P_H__
#define __DM8009P_H__

/* 包含头文件 ---------------------------------------------------------------*/
#include "bsp_fdcan.h"

/* 本模块向内部提供的宏定义 -------------------------------------------------*/
#define YAW_CANID    0x05
#define PITCH1_CANID 0x02

#define YAW_MASTER_ID 0x305
#define PITCH1_MASTER_ID 0x302

typedef struct{
    uint8_t ID;         //电机ID，取CAN_ID的低8位(即Master ID)
    uint8_t Error;      //故障码：1——正常，8——超压，9——欠压，A——过电流，B——MOS 过温，C——电机线圈过温，D——通讯丢失，E——过载
    float Pos;          //表示电机的位置, 单位rad (-PI~PI)
    float Vel;          //表示电机的速度, 单位rad每秒
    float Tor;          //表示电机的扭矩，单位NM
    float Tmos;         //表示驱动上 MOS 的平均温度，单位℃
    float Tcoil;        //表示电机内部线圈的平均温度，单位℃

    float Pos_Last;     //表示电机的上次位置
    float Pos_Total;    //上电后电机相对零点所转动过的总角度

    int32_t cnt;        //转圈计数
	
}DM8009_Pack_t;
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern DM8009_Pack_t Yaw_Measure,Pitch1_Measure;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
HAL_StatusTypeDef DM8009_MIT_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID, float pos, float vel, float kp, float kd, float tor);
void DM8009_Torque_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID,float Torque);
void DM8009_Torque_Damp_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID,float Torque,float Damp);
void DM8009_SetZeroPosition(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM8009_Enable(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM8009_Disable(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM8009_ClearError(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM8009_Conversion(DM8009_Pack_t* Pack,FDCAN_RxFrame_TypeDef  *ptr1);
	
#endif
