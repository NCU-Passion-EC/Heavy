/**
 * @file Joint_Control.c
 * @author  叶金荣
 * @brief  关节电机控制模块
 * @version 1.0
 * @date 2026-10-11
 * 
 * @copyright NCUROBOTEAM  Copyright (c) 2026
 * @attention 该模块负责机械臂的关节电机控制，包括:关节电机PID计算、关节电机使能、遥控器数据处理、关节电机目标位置初始化、关节电机位置限制等。
 *              1)Joint_Motor_PID_Init(void);           // 关节电机PID初始化
 *              2)Joint_Motor_PID_Calc(void);           // 关节电机PID计算
 *              3)Joint_Motor_Enable(void);             // 关节电机使能
 *              4)Joint_Motor_Disable(void);            // 关节电机禁用
 *              5)Joint_Motor_SetZeroPosition(void);    // 关节电机设置零位置
 *              6)Joint_Motor_Control(void);            // 关节电机控制
 *              7)Joint_Motor_Target_Init(void);        // 关节电机目标位置初始化
 *              8)Joint_Motor_Target_Limit(void);       // 关节电机目标位置限制
 */ 
#include "pid.h"
#include "Joint_Control.h"
#include "bsp_fdcan.h"
#include "Mode_Task.h"

#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅

//六个关节，一个夹爪
pid_t Yaw_PID,Pitch1_PID,Pitch2_PID,Roll1_PID,Pitch3_PID,Roll2_PID,Clamp_PID;

//电机的目标参数
float Yaw_Target,Pitch1_Target,Pitch2_Target,Roll1_Target,Pitch3_Target,Roll2_Target,Clamp_Target;

RC_Pos_Delta_t RC_Pos_Delta;	// 遥控模式下电机目标位置的变化值
Arm_Status_t Arm_Status;		// 机械臂状态
// 函数声明
void Joint_Motor_PID_Init(void);
void Joint_Motor_PID_Calc(void);
void Joint_Motor_Enable(void);
void Joint_Motor_Disable(void);
void Joint_Motor_SetZeroPosition(void);
void Joint_Motor_Control(void);
void Joint_Motor_Target_Init(void);
static void Joint_Motor_Target_Limit(void);
void Remote_Mode_SetTarget(RC_Pos_Delta_t *d);
/*-------------------------------- 内部调用函数 -------------------------------------*/

// 电机目标位置限幅,!!!!!!在Joint_Motor_PID_Calc前调用一次
static void Joint_Motor_Target_Limit(void)
{
    Yaw_Target    = Limit_Range(Yaw_Target,-3.14f,3.14f);
    Pitch1_Target = Limit_Range(Pitch1_Target,-3.14f,3.14f);
    Pitch2_Target = Limit_Range(Pitch2_Target,-3.14f,3.14f);
    Roll1_Target  = Limit_Range(Roll1_Target,-3.14f,3.14f);
    Pitch3_Target = Limit_Range(Pitch3_Target,-3.14f,3.14f);
}

// 上电初始化位置为当前位置,!!!!!!在电机使能后、电机控制前调用一次
void Joint_Motor_Target_Init(void)
{
    Yaw_Target    = Yaw_Measure.Pos_Total;
    Pitch1_Target = Pitch1_Measure.Pos_Total;
    Pitch2_Target = Pitch2_Measure.Pos_Total;
    Roll1_Target  = Roll1_Measure.Pos_Total;
    Pitch3_Target = Pitch3_Measure.Pos_Total;
}

/*-------------------------------- 内部调用函数 -------------------------------------*/

/*-------------------------------- PID相关 -------------------------------------*/
/* 机械臂的七个电机PID初始化 */
void Joint_Motor_PID_Init(void)
{
	// 达妙电机限幅先都只给10，后续调的时候再调整
	//				        pid结构体  max_out  max_iout     Kf    Kp    Ki    Kd 
	PID_Improve_Param_Init(&Yaw_PID,    10.0f,    2.0f,    0.0f, 80.0f, 0.0f, 1.0f);
	PID_Improve_Param_Init(&Pitch1_PID, 10.0f,    2.0f,    0.0f, 80.0f, 0.0f, 1.0f);
	PID_Improve_Param_Init(&Pitch2_PID, 10.0f,    2.0f,    0.0f, 80.0f, 0.0f, 1.0f);
	
	//4310
	PID_Improve_Param_Init(&Pitch3_PID, 10.0f,    2.0f,    0.0f, 20.0f, 0.0f, 0.5f);
	PID_Improve_Param_Init(&Roll1_PID,  10.0f,    2.0f,    0.0f, 40.0f, 0.0f, 0.5f);
	
	//2006
}

/* 机械臂的七个电机PID计算 */
void Joint_Motor_PID_Calc(void)
{
	PID_Improve_Calc(&Yaw_PID, 	  Yaw_Measure.Pos_Total, 	  Yaw_Measure.Vel, 	Yaw_Target);
	PID_Improve_Calc(&Pitch1_PID, Pitch1_Measure.Pos_Total, Pitch1_Measure.Vel, Pitch1_Target);
	PID_Improve_Calc(&Pitch2_PID, Pitch2_Measure.Pos_Total, Pitch2_Measure.Vel, Pitch2_Target);
	
	PID_Improve_Calc(&Pitch3_PID, Pitch3_Measure.Pos_Total, Pitch3_Measure.Vel, Pitch3_Target);
	PID_Improve_Calc(&Roll1_PID,  Roll1_Measure.Pos_Total,  Roll1_Measure.Vel,  Roll1_Target);
	
}
/*-------------------------------- PID相关 -------------------------------------*/

// 电机使能
//这里我想的是直接在每个电机使能时，都初始化一次目标位置，做冗余保护
void Joint_Motor_Enable(void)
{
    if(Yaw_Measure.Error != 1)
    {
        DM8009_ClearError(&FDCAN3_TxFrame,YAW_CANID);
        DM8009_Enable(&FDCAN3_TxFrame,YAW_CANID);
        Joint_Motor_Target_Init();
    }
    if(Pitch1_Measure.Error != 1)
    {
        DM8009_ClearError(&FDCAN3_TxFrame,PITCH1_CANID);
        DM8009_Enable(&FDCAN3_TxFrame,PITCH1_CANID);
        Joint_Motor_Target_Init();
    }
    if(Pitch2_Measure.Error != 1)
    {
        DM4340_ClearError(&FDCAN3_TxFrame,PITCH2_CANID);
        DM4340_Enable(&FDCAN3_TxFrame,PITCH2_CANID);
        Joint_Motor_Target_Init();
    }
    if(Roll1_Measure.Error != 1)
    {
        DM4310_ClearError(&FDCAN3_TxFrame,ROLL1_CANID);
        DM4310_Enable(&FDCAN3_TxFrame,ROLL1_CANID);
        Joint_Motor_Target_Init();
    }
    if(Pitch3_Measure.Error != 1)
    {
        DM4310_ClearError(&FDCAN3_TxFrame,PITCH3_CANID);
        DM4310_Enable(&FDCAN3_TxFrame,PITCH3_CANID);
        Joint_Motor_Target_Init();
    }
	if(Yaw_Measure.Error == 1 && Pitch1_Measure.Error == 1 && Pitch2_Measure.Error == 1 \
		&& Pitch3_Measure.Error == 1 && Roll1_Measure.Error == 1)
			Arm_Status.IsAllEnable = Ready;
	else	Arm_Status.IsAllEnable = Fault;    
}

// 电机失能
void Joint_Motor_Disable(void)
{
    if(Yaw_Measure.Error == 1)
    {
        DM8009_Disable(&FDCAN3_TxFrame,YAW_CANID);
    }
    if(Pitch1_Measure.Error == 1)
    {
        DM8009_Disable(&FDCAN3_TxFrame,PITCH1_CANID);
    }
    if(Pitch2_Measure.Error == 1)
    {
        DM4340_Disable(&FDCAN3_TxFrame,PITCH2_CANID);
    }
    if(Roll1_Measure.Error == 1)
    {
        DM4310_Disable(&FDCAN3_TxFrame,ROLL1_CANID);
    }
    if(Pitch3_Measure.Error == 1)
    {
        DM4310_Disable(&FDCAN3_TxFrame,PITCH3_CANID);
    }   
    Arm_Status.IsAllEnable = Fault;
}

// 电机设置零点
void Joint_Motor_SetZeroPosition(void)
{
    DM8009_SetZeroPosition(&FDCAN3_TxFrame,YAW_CANID);
    DM8009_SetZeroPosition(&FDCAN3_TxFrame,PITCH1_CANID);
    DM4340_SetZeroPosition(&FDCAN3_TxFrame,PITCH2_CANID);
    DM4310_SetZeroPosition(&FDCAN3_TxFrame,ROLL1_CANID);
    DM4310_SetZeroPosition(&FDCAN3_TxFrame,PITCH3_CANID);
}

// 电机控制
void Joint_Motor_Control(void)
{
    Joint_Motor_Target_Limit();
    Joint_Motor_PID_Calc();
    // FDCAN3发送
    DM8009_Torque_Control(&FDCAN3_TxFrame,YAW_CANID,Yaw_PID.pos_out * Arm_Status.IsAllEnable);
    DM8009_Torque_Control(&FDCAN3_TxFrame,PITCH1_CANID,Pitch1_PID.pos_out * Arm_Status.IsAllEnable);
    DM4340_Torque_Control(&FDCAN3_TxFrame,PITCH2_CANID,Pitch2_PID.pos_out * Arm_Status.IsAllEnable);
    DM4310_Torque_Control(&FDCAN3_TxFrame,ROLL1_CANID,Roll1_PID.pos_out * Arm_Status.IsAllEnable);  
    DM4310_Torque_Control(&FDCAN3_TxFrame,PITCH3_CANID,Pitch3_PID.pos_out * Arm_Status.IsAllEnable);
}

void Remote_Mode_SetTarget(RC_Pos_Delta_t *d)
{
    Yaw_Target += d->d_Yaw;
    Pitch1_Target += d->d_Pitch1;
    Pitch2_Target += d->d_Pitch2;
    Roll1_Target += d->d_Roll1;
}
