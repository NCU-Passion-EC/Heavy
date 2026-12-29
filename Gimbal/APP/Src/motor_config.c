#include "motor_config.h"
#include "motor_data.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include <stddef.h>

// 电机例化
DM4310_Pack_t Yaw_Motor, Pitch_Motor, Dial_Motor;
M3508_motor_measure_t Friction_Motor_L1, Friction_Motor_R1, Friction_Motor_M1, Friction_Motor_L2, Friction_Motor_R2, Friction_Motor_M2;
M2006_motor_measure_t Track_Motor, Clamp_Motor;
Motor_Config_t L1Friction, R1Friction, M1Friction, L2Friction, R2Friction, M2Friction, Track, Clamp, Yaw, Pitch, Dial;

// 以下变量本来可以设为static，但是为了方便调参，还是设为全局变量
// pid结构体
pid_t Friction_Motor_L1_Speed_PID,Friction_Motor_R1_Speed_PID,Friction_Motor_M1_Speed_PID; //摩擦轮PID
pid_t Friction_Motor_L2_Speed_PID,Friction_Motor_R2_Speed_PID,Friction_Motor_M2_Speed_PID;
pid_t Dial_Motor_Pos_PID; //拨盘PID
pid_t Gimbal_InitMode_Yaw_PID,Gimbal_SeparationMode_Yaw_PID,Gimbal_FollowMode_Yaw_PID,Gimbal_AutoAimMode_Yaw_PID;         //Yaw轴位置控制PID结构体
pid_t Gimbal_InitMode_Pitch_PID,Gimbal_SeparationMode_Pitch_PID,Gimbal_FollowMode_Pitch_PID,Gimbal_AutoAimMode_Pitch_PID; //Pitch轴位置控制PID结构体
pid_t Track_Motor_PID,Clamp_Motor_PID; //取头机构PID结构体

/* -------------------------------------- PID参数相关 ----------------------------------------------*/
static void Gimbal_PID_Init(void)
{
    /* ---------------------初始化模式----------------------*/
	PID_Improve_Param_Init(&Gimbal_InitMode_Yaw_PID,          6.8,   0.2f,  15.5,    25,  0.01f, 0.5f);
    PID_Improve_Param_Init(&Gimbal_InitMode_Pitch_PID,        6.8,   0.2,   15.5,    18,  0.2f,  0.25f);
	/* ---------------------分离模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_SeparationMode_Yaw_PID,    6.8,   0.2f,  500.5,   35,  0.01f, 1.9f);
    // PID_Improve_Param_Init(&Gimbal_SeparationMode_Pitch_PID,  6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
	PID_Improve_Param_Init(&Gimbal_SeparationMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);
    /* ---------------------跟随模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_FollowMode_Yaw_PID,        6.8,   0.35f, 600.0f,  35,  0.1f,  2.8f);
    // PID_Improve_Param_Init(&Gimbal_FollowMode_Pitch_PID,      6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_FollowMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);
	/* ---------------------自瞄模式------------------------*/
	// PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,       6.9,   0.2f,  2700.0f, 120, 0.02f, 5.5);
    // PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,     6.9,   1.4f,  1400.0f, 70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,       6.8,   0.35f, 600.0f,  35,  0.1f,  2.8f);
    // PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,     6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);

    //摩擦轮电机PID初始化
    //第一级
    PID_Param_Init(&Friction_Motor_L1_Speed_PID,POSITION_PID,16384,1200,13,0,0);	
    PID_Param_Init(&Friction_Motor_R1_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    PID_Param_Init(&Friction_Motor_M1_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    //第二级
    PID_Param_Init(&Friction_Motor_L2_Speed_PID,POSITION_PID,16384,1200,13,0,0);	
    PID_Param_Init(&Friction_Motor_R2_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    PID_Param_Init(&Friction_Motor_M2_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    //拨盘电机PID初始化	
    PID_Improve_Param_Init(&Dial_Motor_Pos_PID, 7.0f, 1.0f, 0.0f, 30, 0, 0.05);

    //取头机构电机PID初始化
    PID_Param_Init(&Track_Motor_PID,POSITION_PID,10000,1000,1,0,0);
	PID_Param_Init(&Clamp_Motor_PID,POSITION_PID,10000,1000,1,0,0);
}

static void Motor_PID_Init(void)
{
    Gimbal_PID_Init();
    Dial.ppid      = &Dial_Motor_Pos_PID;
    Yaw.ppid       = &Gimbal_InitMode_Yaw_PID;
    Pitch.ppid     = &Gimbal_InitMode_Pitch_PID;

    L1Friction.ppid = &Friction_Motor_L1_Speed_PID;
    R1Friction.ppid = &Friction_Motor_R1_Speed_PID;
    M1Friction.ppid = &Friction_Motor_M1_Speed_PID;

    L2Friction.ppid = &Friction_Motor_L2_Speed_PID;
    R2Friction.ppid = &Friction_Motor_R2_Speed_PID;
    M2Friction.ppid = &Friction_Motor_M2_Speed_PID;

    Track.ppid = &Track_Motor_PID;
	Clamp.ppid = &Clamp_Motor_PID;
}

static void Motor_PID_Update(void)
{
    if(Gimbal_Mode_Get() == INIT_MODE)
    {
        Yaw.ppid   = &Gimbal_InitMode_Yaw_PID;
        Pitch.ppid = &Gimbal_InitMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == SEPARATION_MODE)
    {
        Yaw.ppid   = &Gimbal_SeparationMode_Yaw_PID;
        Pitch.ppid = &Gimbal_SeparationMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == FOLLOW_MODE)
    {
        Yaw.ppid    = &Gimbal_FollowMode_Yaw_PID;
        Pitch.ppid  = &Gimbal_FollowMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == AUTO_AIM_ARMOR_MODE)
    {
        Yaw.ppid    = &Gimbal_AutoAimMode_Yaw_PID;
        Pitch.ppid  = &Gimbal_AutoAimMode_Pitch_PID;
    }
}
/* -------------------------------------- PID参数相关 ----------------------------------------------*/

/* ------------------------------------- 外部调用接口 ----------------------------------------------*/
void Motor_Config_Init(void)
{
    Motor_PID_Init();
    Motor_Target_Init();
}

void Motor_Config_Update(void)
{
    Remote_Input_Scale_Update();   //先更新遥控输入衰减系数
    Motor_PID_Update();
    Motor_Data_Update();
}
/* ------------------------------------- 外部调用接口 ----------------------------------------------*/
