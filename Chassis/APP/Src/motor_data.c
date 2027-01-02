#include "motor_data.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include "motor_config.h"
#include "math.h"

#define RISE_STALL_SPEED_TH      10.0f   // 输出轴转速阈值，rad/s
#define RISE_STALL_TORQUE_TH     2.0f    // 输出轴扭矩阈值，N.m
#define RISE_STALL_CONFIRM_CNT   5       // 连续判堵拍数，防止启动瞬间误判

/* ------------------------------------- 电机目标值处理 ----------------------------------------------*/
static void Chassis_Vector_To_Mecanum_Wheel_Speed(const float Vx_set, const float Vy_set, const float Wz_set)
{
	LF_Wheel.target_spe = -Vx_set - Vy_set - Wz_set;
	RF_Wheel.target_spe = -Vx_set + Vy_set - Wz_set;
	RR_Wheel.target_spe =  Vx_set + Vy_set - Wz_set;
	LR_Wheel.target_spe =  Vx_set - Vy_set - Wz_set;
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
				Vx_set = Remote_Pack.rc.std_ch2 * 5000.0f * remote_scale;
				Vy_set = Remote_Pack.rc.std_ch3 * 5000.0f * remote_scale;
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
static float Rise_Motor_Stall_Monitor(Motor_Config_t *motor, float vel, float tor, float target)	// 输出轴
{
	if((fabs(vel) < RISE_STALL_SPEED_TH) && (fabs(tor) > RISE_STALL_TORQUE_TH))
	{
		if(motor->stall_cnt < RISE_STALL_CONFIRM_CNT)
			motor->stall_cnt++;
		if(motor->stall_cnt >= RISE_STALL_CONFIRM_CNT)
			motor->stall = true;    // 锁存后不再随扭矩回落自动解除
	}
	else
		motor->stall_cnt = 0;

	return motor->stall ? 0.0f : target;
}
static void Rise_Stall_Clear(void)
{
	F_Rise.stall  = RM_Rise.stall = LM_Rise.stall = false;
	RR_Rise.stall = LR_Rise.stall = false;
	F_Rise.stall_cnt  = RM_Rise.stall_cnt = LM_Rise.stall_cnt = 0;
	RR_Rise.stall_cnt = LR_Rise.stall_cnt = 0;
}
static void Rise_Target_Update(void)
{
	static Rise_Mode_enum Rise_State_Last = FR_PUSH;
	static Chassis_Mode_enum Chassis_Mode_Last = STOP_MODE;
	// 模式或抬升状态切换时释放堵转锁存，让下一步动作重新发力
	if((Rise_State != Rise_State_Last) || (Chassis_Mode_Get() != Chassis_Mode_Last))
	{
		Rise_Stall_Clear();
		Rise_State_Last = Rise_State;
		Chassis_Mode_Last = Chassis_Mode_Get();
	}

	F_Rise.target_spe  = Rise_Motor_Stall_Monitor(&F_Rise,  F_Rise_Motor.output_speed_rad,  F_Rise_Motor.output_torque,  RISE_MOTOR_SPEED_DEFAULT * Switch_Var.F_Rise);
	RM_Rise.target_spe = Rise_Motor_Stall_Monitor(&RM_Rise, RM_Rise_Motor.output_speed_rad, RM_Rise_Motor.output_torque, RISE_MOTOR_SPEED_DEFAULT * Switch_Var.M_Rise);
	LM_Rise.target_spe = Rise_Motor_Stall_Monitor(&LM_Rise, LM_Rise_Motor.output_speed_rad, LM_Rise_Motor.output_torque, RISE_MOTOR_SPEED_DEFAULT * Switch_Var.M_Rise);
	RR_Rise.target_spe = Rise_Motor_Stall_Monitor(&RR_Rise, RR_Rise_Motor.output_speed_rad, RR_Rise_Motor.output_torque, RISE_MOTOR_SPEED_DEFAULT * Switch_Var.R_Rise);
	LR_Rise.target_spe = Rise_Motor_Stall_Monitor(&LR_Rise, LR_Rise_Motor.output_speed_rad, LR_Rise_Motor.output_torque, RISE_MOTOR_SPEED_DEFAULT * Switch_Var.R_Rise);
}

/* ------------------------------------- 外部调用函数 ----------------------------------------------*/
void Motor_Target_Init(void)
{
	LF_Wheel.target_spe = 0.0f;
	RF_Wheel.target_spe = 0.0f;
	RR_Wheel.target_spe = 0.0f;
	LR_Wheel.target_spe = 0.0f;
	F_Rise.target_spe  = 0.0f;
	RM_Rise.target_spe = 0.0f;
	LM_Rise.target_spe = 0.0f;
	RR_Rise.target_spe = 0.0f;
	LR_Rise.target_spe = 0.0f;
}

void Motor_Data_Update(void)
{
    Wheel_Target_Update();
    Rise_Target_Update();
}
