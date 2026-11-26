#include "motor_config.h"
#include "DM4310.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include "pid.h"

M3508_motor_measure_t LF_Wheel_Motor, RF_Wheel_Motor, RR_Wheel_Motor, LR_Wheel_Motor;
DM4310_Pack_t L_Rise_Motor, R_Rise_Motor;
DM4310_Pack_t Yaw_Motor;	// Yaw电机和双板通信在同一路CAN上，底盘可以直接读取电机数据
Motor_Config_t LF_Wheel, RF_Wheel, RR_Wheel, LR_Wheel, L_Rise, R_Rise;
static pid_t FollowMode_PID;

/* -------------------------------------- PID参数相关 ----------------------------------------------*/
static void Motor_PID_Init(void)
{
	PID_Param_Init(&LF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&LR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);

	PID_Improve_Param_Init(&L_Rise.pid, 10, 1, 0.0f, 0.0f, 0.0f, 0.0f);
    PID_Improve_Param_Init(&R_Rise.pid, 10, 1, 0.0f, 0.0f, 0.0f, 0.0f);

    PID_Param_Init(&FollowMode_PID, POSITION_PID, 4000, 500, 1, 0, 0);
}
/* -------------------------------------- PID参数相关 ----------------------------------------------*/

/* ------------------------------------- 电机目标值处理 ----------------------------------------------*/
static void Motor_Target_Init(void)
{
	LF_Wheel.target_spe = 0.0f;
	RF_Wheel.target_spe = 0.0f;
	RR_Wheel.target_spe = 0.0f;
	LR_Wheel.target_spe = 0.0f;
	L_Rise.target_pos = L_Rise_Motor.Pos_Total;
	R_Rise.target_pos = R_Rise_Motor.Pos_Total;
}

static void Chassis_Vector_To_Mecanum_Wheel_Speed(const float Vx_set, const float Vy_set, const float Wz_set)
{
	//左手系，底盘正对的方向是y
	LF_Wheel.target_spe = -Vx_set - Vy_set - Wz_set;
	RF_Wheel.target_spe = -Vx_set + Vy_set - Wz_set;
	RR_Wheel.target_pos =  Vx_set + Vy_set - Wz_set;
	LR_Wheel.target_pos =  Vx_set - Vy_set - Wz_set;
}
static void Wheel_Target_Update(void)
{
    float remote_scale = Remote_Input_Get_Scale();
    static float Vx_set, Vy_set, Wz_set;
	switch(Control_Mode)
	{
		case MOUSEKEY_CONTROL:
			if(Chassis_Mode_Get() == FOLLOW_MODE || Chassis_Mode_Get() == RISE_MODE)
			{
				if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_A && Vx_set < 5000.0f)
					Vx_set += 100.0f;
				else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_D && Vx_set > -5000.0f)
					Vx_set -= 100.0f;
				else
					Vx_set = 0.0f;

				if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_W && Vy_set < 4000.0f)
					Vy_set += 100.0f;
				else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_S && Vy_set > -4000.0f)
					Vy_set -= 100.0f;
				else
					Vy_set = 0.0f;

				Wz_set = PID_Calc(&FollowMode_PID, YAW_MIDDLE_ANGLE - Yaw_Motor.Pos_Total, 0);
			}
			else if(Chassis_Mode_Get() == TAKEHEAD_MODE)
			{
				if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_A && Vx_set < 5000.0f)
					Vx_set += 100.0f;
				else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_D && Vx_set > -5000.0f)
					Vx_set -= 100.0f;
				else
					Vx_set = 0.0f;

				Vy_set = 0.0f;
				Wz_set = 0.0f;
			}
			else
			{
				Vx_set = 0.0f;
				Vy_set = 0.0f;
				Wz_set = 0.0f;
			}
			break;
		case SHOOT_CONTROL:
			Vx_set = 0.0f;
			Vy_set = 0.0f;
			Wz_set = 0.0f;
			break;
		case REMOTE_CONTROL:
			if(Chassis_Mode_Get() == FOLLOW_MODE || Chassis_Mode_Get() == RISE_MODE)
			{
				Vx_set = Remote_Pack.rc.ch2 * 10.0f * remote_scale;
				Vy_set = Remote_Pack.rc.ch3 * 10.0f * remote_scale;
				Wz_set = PID_Calc(&FollowMode_PID, YAW_MIDDLE_ANGLE - Yaw_Motor.Pos_Total, 0);
			}
			else
			{
				Vx_set = 0.0f;
				Vy_set = 0.0f;
				Wz_set = 0.0f;
			}
			break;
		default: break;
	}
	Chassis_Vector_To_Mecanum_Wheel_Speed(Vx_set, Vy_set, Wz_set);
}
static void Rise_Target_Update(void)
{
    // 这部分还不知道机械结构，先这样占位
    L_Rise.target_pos = L_Rise_Motor.Pos_Total;
	R_Rise.target_pos = R_Rise_Motor.Pos_Total;
}

static void Motor_Target_Update(void)
{
    Wheel_Target_Update();
    if(Chassis_Mode_Get() == RISE_MODE)
        Rise_Target_Update();
}
/* ------------------------------------- 电机目标值处理 ----------------------------------------------*/



void Motor_Config_Init(void)
{
	Motor_PID_Init();
	Motor_Target_Init();
}

void Motor_Config_Update(void)
{
    Remote_Input_Scale_Update();
    Motor_Target_Update();
}
