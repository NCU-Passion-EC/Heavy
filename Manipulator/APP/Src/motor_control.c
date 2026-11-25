#include "motor_control.h"
#include "bsp_usart.h"
#include "fdcan.h"
#include "arm_gravity_compensation.h"

#define Limit_Range(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

Arm_Gravity_Torque_t Tor_Comp;
Arm_Gravity_Param_t param =
{
    .link =
    {
        { .loading = PITCH1_LOADING, .link_len = PITCH1_2_LENGTH, .cm_distance = PITCH1_Z1_DISTANCE, .init_angle = PITCH1_INIT_ANGLE, .cm_deflection = PITCH1_Z1_DEFLECTION },
        { .loading = PITCH2_LOADING, .link_len = PITCH2_3_LENGTH, .cm_distance = PITCH2_Z2_DISTANCE, .init_angle = PITCH1_2_INIT_ANGLE, .cm_deflection = PITCH2_Z2_DEFLECTION },
        { .loading = PITCH3_LOADING, .link_len = 0.000f, .cm_distance = PITCH3_Z3_DISTANCE, .init_angle = PITCH2_3_INIT_ANGLE, .cm_deflection = 0.000f },
    }
};

static void Compensation_Get(void)
{
    Arm_Gravity_Compensation(&param, Pitch1_Motor.Pos_Total, Pitch2_Motor.Pos_Total, Pitch3_Motor.Pos_Total, &Tor_Comp);
}

static void Motor_PID_Calc(void)
{
    PID_Improve_Calc(&Yaw.pid,    Yaw_Motor.Pos_Total,    Yaw_Motor.Vel,    Yaw.target_pos);
    PID_Improve_Calc(&Pitch1.pid, Pitch1_Motor.Pos_Total, Pitch1_Motor.Vel, Pitch1.target_pos);
    PID_Improve_Calc(&Pitch2.pid, Pitch2_Motor.Pos_Total, Pitch2_Motor.Vel, Pitch2.target_pos);
    PID_Improve_Calc(&Pitch3.pid, Pitch3_Motor.Pos_Total, Pitch3_Motor.Vel, Pitch3.target_pos);
    PID_Improve_Calc(&Roll1.pid,  Roll1_Motor.Pos_Total,  Roll1_Motor.Vel,  Roll1.target_pos);

    PID_Calc(&Roll2.pid_pos, Roll2_Motor.output_total_angle_rad, Roll2.target_pos);
    PID_Calc(&Roll2.pid_spe, Roll2_Motor.output_speed_rad,       Roll2.pid_pos.pos_out);
    PID_Calc(&Clamp.pid_pos, Clamp_Motor.output_total_angle_rad, Clamp.target_pos);
    PID_Calc(&Clamp.pid_spe, Clamp_Motor.output_speed_rad,       Clamp.pid_pos.pos_out);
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
        DM4340_ClearError(&hfdcan1, YAW_CANID);
        DM4340_Enable(&hfdcan1, YAW_CANID);
    }
    if(Pitch1_Motor.Error != 1)
    {
        DM8009_ClearError(&hfdcan1, PITCH1_CANID);
        DM8009_Enable(&hfdcan1, PITCH1_CANID);
    }
    if(Pitch2_Motor.Error != 1)
    {
        DM4340_ClearError(&hfdcan1, PITCH2_CANID);
        DM4340_Enable(&hfdcan1, PITCH2_CANID);
    }
    if(Pitch3_Motor.Error != 1)
    {
        DM4310_ClearError(&hfdcan2, PITCH3_CANID);
        DM4310_Enable(&hfdcan2, PITCH3_CANID);
    }
    if(Roll1_Motor.Error != 1)
    {
        DM4310_ClearError(&hfdcan2, ROLL1_CANID);
        DM4310_Enable(&hfdcan2, ROLL1_CANID);
    }
}

void Motor_Control(void)
{
    Motor_Enable();
    Compensation_Get();
    Motor_PID_Calc();
    // Yaw_Torque_Control(Yaw.pid.pos_out);
    // Pitch1_Torque_Control(Pitch1.pid.pos_out, Tor_Comp.Pitch1);
    // Pitch2_Torque_Control(Pitch2.pid.pos_out, Tor_Comp.Pitch2);
    // Pitch3_Torque_Control(Pitch3.pid.pos_out, Tor_Comp.Pitch3);
    // Roll1_Torque_Control(Roll1.pid.pos_out);
    // Tail_Torque_Control(Roll2.pid_spe.pos_out, Clamp.pid_spe.pos_out);

    Yaw_Torque_Control(Yaw.pid.pos_out);
    Pitch1_Torque_Control(Pitch1.pid.pos_out,0);
    Pitch2_Torque_Control(Pitch2.pid.pos_out,0);
    Pitch3_Torque_Control(Pitch3.pid.pos_out,0);
    Roll1_Torque_Control(Roll1.pid.pos_out);
    Tail_Torque_Control(0,0);
}
