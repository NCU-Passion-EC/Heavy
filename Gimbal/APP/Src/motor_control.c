#include "motor_control.h"
#include "motor_data.h"
#include "bsp_can.h"
#include "monitor.h"
#include "motor_config.h"
#include "mode_manager.h"
#include "communication.h"
#include "APP_Tasks.h"

/* ------------------------------ 电机控制 ------------------------------ */
static void Motor_PID_Calc(void)
{
    //发射
	//第一级摩擦轮
    PID_Calc(L1Friction.ppid, Friction_Motor_L1_Get_Speed, *L1Friction.target);//左边摩擦轮速度
    PID_Calc(R1Friction.ppid, Friction_Motor_R1_Get_Speed, *R1Friction.target);//右边摩擦轮速度 
    PID_Calc(M1Friction.ppid, Friction_Motor_M1_Get_Speed, *M1Friction.target);//中间摩擦轮速度
	//第二级摩擦轮
    PID_Calc(L2Friction.ppid, Friction_Motor_L2_Get_Speed, *L2Friction.target);//左边摩擦轮速度
    PID_Calc(R2Friction.ppid, Friction_Motor_R2_Get_Speed, *R2Friction.target);//右边摩擦轮速度 
    PID_Calc(M2Friction.ppid, Friction_Motor_M2_Get_Speed, *M2Friction.target);//中间摩擦轮速度

    PID_Improve_Calc(Dial.ppid, Dial_Motor_Get_Pos, Dial_Motor_Get_Speed, *Dial.target);
    //云台
    PID_Improve_Calc(Yaw.ppid,   *pYaw_Get_Pos,   *pYaw_Get_Vel,   *Yaw.target);
    PID_Improve_Calc(Pitch.ppid, *pPitch_Get_Pos, *pPitch_Get_Vel, *Pitch.target);

	//取头
	PID_Calc(Track.ppid, Track_Motor_Get_Speed, *Track.target);
	PID_Calc(Clamp.ppid, Clamp_Motor_Get_Speed, *Clamp.target);
}
static void Motor_Enable(void)
{
	static uint16_t retry_cnt = 0;
	//故障或还没收到反馈时，每100ms重试一次清错+使能，避免每2ms发一次使能/清错干扰MIT控制帧
	if(retry_cnt > 0)
	{
		retry_cnt--;
		return;
	}
	retry_cnt = 50;

	if(Yaw_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, YAW_MOTOR_CANID);
		DM4310_Enable(&hcan2, YAW_MOTOR_CANID);
	}
	if(Pitch_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan1, PITCH_MOTOR_CANID);
		DM4310_Enable(&hcan1, PITCH_MOTOR_CANID);
	}
	if(Dial_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, DIAL_MOTOR_CANID);
		DM4310_Enable(&hcan2, DIAL_MOTOR_CANID);
	}
}

void Motor_Control(void)
{
	Motor_Enable();
	Motor_PID_Calc();
	//调试阶段先给0力矩，防止首次上电云台乱动；确认方向/限位后再换成各轴PID输出
	Gimbal_Yaw_Torque_Control(Yaw.ppid->pos_out);		//Yaw.ppid->pos_out		can2
	Gimbal_Pitch_Torque_Control(Pitch.ppid->pos_out);	//Pitch.ppid->pos_out   can1
	Gimbal_Dial_Torque_Control(Dial.ppid->pos_out);		//Dial.ppid->pos_out    can2
	Gimbal_Friction_First_Current_Control(L1Friction.ppid->pos_out, R1Friction.ppid->pos_out, M1Friction.ppid->pos_out);   // can1
	Gimbal_Friction_Second_Current_Control(L2Friction.ppid->pos_out, R2Friction.ppid->pos_out, M2Friction.ppid->pos_out);   // can1
	TakeHead_Current_Control(Track.ppid->pos_out, Clamp.ppid->pos_out);	// can2

	Gimbal_MiniPC_Data_Send();	// uart6，函数内部有 1/4 分频，2ms 调用 → 约 125Hz
	Gimbal_Custom_Data_Send();	// can2
	Gimbal_Remote_Data_Send();	// can2，云台 -> 底盘/机械臂 遥控数据（0x110）
    Gimbal_UI_Data_Send(0, 0, 0, 0 , 0, 0);// 这部分后面调车的时候再来补
    Gimbal_Version_Data_Send();	// can2，内部 1/500 分频 → 1Hz，广播固件版本号 0x150

	// Gimbal_Yaw_Torque_Control(0);		//Yaw.ppid->pos_out		can2
	// Gimbal_Pitch_Torque_Control(0);		//Pitch.ppid->pos_out   can1
	// Gimbal_Dial_Torque_Control(0);		//Dial.ppid->pos_out    can2
	// Gimbal_Friction_First_Current_Control(0,0,0);    // can1
	// Gimbal_Friction_Second_Current_Control(0,0,0);   // can1
	// TakeHead_Current_Control(0, 0);	// can2
	
	BSP_CAN_Tx_Process();   //兜底：发送完成中断之外，再补一次本周期入队的帧
}
/* ------------------------------ 电机控制 ------------------------------ */
