#include "motor_config.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include "pid.h"

M3508_motor_measure_t LF_Wheel_Motor, RF_Wheel_Motor, RR_Wheel_Motor, LR_Wheel_Motor, L_Rise_Motor, R_Rise_Motor;
Motor_Config_t LF_Wheel, RF_Wheel, RR_Wheel, LR_Wheel, L_Rise, R_Rise;
static pid_t FollowMode_PID;

float Yaw_Angle;    // 这个由云台发过来，先在这里定义一下

static void Motor_PID_Init(void)
{
	PID_Param_Init(&LF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&LR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);

    PID_Param_Init(&L_Rise.pid_spe, POSITION_PID, 4.5f, 0.5f, 1, 0, 0);
    PID_Param_Init(&L_Rise.pid_pos, POSITION_PID, 10.0f, 1.0f, 1.0f, 0, 0);
    PID_Param_Init(&R_Rise.pid_spe, POSITION_PID, 4.5f, 0.5f, 1, 0, 0);
    PID_Param_Init(&R_Rise.pid_pos, POSITION_PID, 10.0f, 1.0f, 1.0f, 0, 0);

    PID_Param_Init(&FollowMode_PID, POSITION_PID, 4000, 500, 1, 0, 0);
}

static void Motor_Target_Init(void)
{
	LF_Wheel.target_spe = 0.0f;
	RF_Wheel.target_spe = 0.0f;
	RR_Wheel.target_spe = 0.0f;
	LR_Wheel.target_spe = 0.0f;
	L_Rise.target_pos = L_Rise_Motor.output_total_angle_rad;
	R_Rise.target_pos = R_Rise_Motor.output_total_angle_rad;
}

static void Chassis_Vector_To_Mecanum_Wheel_Speed(const float Vx_set, const float Vy_set, const float Wz_set)
{
	//左手系，底盘正对的方向是y
	LF_Wheel.target_spe = -Vx_set - Vy_set - Wz_set;
	RF_Wheel.target_spe = -Vx_set + Vy_set - Wz_set;
	RR_Wheel.target_pos =  Vx_set + Vy_set - Wz_set;
	LR_Wheel.target_pos =  Vx_set - Vy_set - Wz_set;
}
static void Wheel_Target_Set(void)
{
    float remote_scale = Remote_Input_Get_Scale();
    static float Vx_set, Vy_set, Wz_set;
    switch(Chassis_Mode_Get())
    {
        case STOP_MODE:
            Vx_set = 0.0f;
			Vy_set = 0.0f;
			Wz_set = 0.0f;
			break;
        case SEPARATION_MODE:
			Vx_set = 0;
			Vy_set = Remote_Pack.rc.ch3 * 10.0f * remote_scale;
			Wz_set = Remote_Pack.rc.ch2 * 5.0f * remote_scale;
			break;
		case FOLLOW_MODE:
        case RISE_MODE:
			Vx_set = Remote_Pack.rc.ch2 * 10.0f * remote_scale;
			Vy_set = Remote_Pack.rc.ch3 * 10.0f * remote_scale;
			Wz_set = PID_Calc(&FollowMode_PID, YAW_MIDDLE_ANGLE - Yaw_Angle, 0);
			break;
        default: break;
    }
	Chassis_Vector_To_Mecanum_Wheel_Speed(Vx_set, Vy_set, Wz_set);
}

static void Rise_Target_Set(void)
{
    // 这部分还不知道机械结构，先这样占位
    L_Rise.target_pos = L_Rise_Motor.output_total_angle_rad;
	R_Rise.target_pos = R_Rise_Motor.output_total_angle_rad;
}

static void Motor_Target_Update(void)
{
    Wheel_Target_Set();
    if(Chassis_Mode_Get() == RISE_MODE)
        Rise_Target_Set();
}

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
