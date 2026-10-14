#ifndef __DM4310P_H__
#define __DM4310P_H__

/* 包含头文件 ---------------------------------------------------------------*/
#include "bsp_fdcan.h"

/* 本模块向内部提供的宏定义 -------------------------------------------------*/
#define ROLL1_CANID   0x04
#define PITCH3_CANID  0x06

#define ROLL1_MASTER_ID 0x304
#define PITCH3_MASTER_ID 0x306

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
	
}DM4310_Pack_t;
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct{
    float P_des;
    float P_meas;
    float V_des;
    float V_meas;
    float Tor;
}MIT_Control_t;

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern DM4310_Pack_t Roll1_Measure,Pitch3_Measure;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
HAL_StatusTypeDef DM4310_MIT_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID, float pos, float vel, float kp, float kd, float tor);
void DM4310_Torque_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID,float Torque);
void DM4310_Torque_Damp_Control(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID,float Torque,float Damp);
void DM4310_SetZeroPosition(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM4310_Enable(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM4310_Disable(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM4310_ClearError(FDCAN_TxFrame_TypeDef  *FDCAN_TxFrame,uint16_t ID);
void DM4310_Conversion(DM4310_Pack_t* Pack,FDCAN_RxFrame_TypeDef  *ptr1);
	
#endif
