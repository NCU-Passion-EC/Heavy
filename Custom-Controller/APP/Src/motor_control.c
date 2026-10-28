#include "motor_control.h"
#include "arm_gravity_compensation.h"
#include "motor_config.h"

Arm_Gravity_Torque_t Tor_Comp;
Arm_Gravity_Param_t param =
{
    .link =
    {
        { .loading = PITCH1_LOADING, .link_len = PITCH1_2_LENGTH, .cm_distance = PITCH1_Z1_DISTANCE, .init_angle = PITCH1_INIT_ANGLE, .cm_deflection = 0.000f },
        { .loading = PITCH2_LOADING, .link_len = PITCH2_3_LENGTH, .cm_distance = PITCH2_Z2_DISTANCE, .init_angle = PITCH1_2_INIT_ANGLE, .cm_deflection = 0.000f },
        { .loading = PITCH3_LOADING, .link_len = 0.000f, .cm_distance = PITCH3_Z3_DISTANCE, .init_angle = PITCH2_3_INIT_ANGLE, .cm_deflection = 0.000f },
    }
};

/*----------------------------- PID计算 -----------------------------------*/
void Motor_PID_Calc(void)
{
	PID_Calc(&Yaw.pid_pos,   Yaw_Motor.total_angle_rad, Yaw.target_pos);
    PID_Calc(&Yaw.pid_speed, Yaw_Motor.speed_rad,       Yaw.pid_pos.pos_out);
    
    PID_Calc(&Pitch1.pid_pos,   Pitch1_Motor.output_total_angle_rad, Pitch1.target_pos);
    PID_Calc(&Pitch1.pid_speed, Pitch1_Motor.output_speed_rad,       Pitch1.pid_pos.pos_out);
    
    PID_Calc(&Pitch2.pid_pos,   Pitch2_Motor.output_total_angle_rad, Pitch2.target_pos);
    PID_Calc(&Pitch2.pid_speed, Pitch2_Motor.output_speed_rad,       Pitch2.pid_pos.pos_out);
    
    PID_Calc(&Pitch3.pid_pos,   Pitch3_Motor.output_total_angle_rad, Pitch3.target_pos);
    PID_Calc(&Pitch3.pid_speed, Pitch3_Motor.output_speed_rad,       Pitch3.pid_pos.pos_out);
    
    PID_Calc(&Roll1.pid_pos,   Roll1_Motor.total_angle_rad, Roll1.target_pos);
    PID_Calc(&Roll1.pid_speed, Roll1_Motor.speed_rad,       Roll1.pid_pos.pos_out);
    
    PID_Calc(&Roll2.pid_pos,   Roll2_Motor.total_angle_rad, Roll2.target_pos);
    PID_Calc(&Roll2.pid_speed, Roll2_Motor.speed_rad,       Roll2.pid_pos.pos_out);
}
/*----------------------------- PID计算 -----------------------------------*/

/*--------------------------- 目标角度获取 --------------------------------*/
void FreeMode_Pos_Set(void)
{
	Yaw.target_pos    = Yaw_Motor.total_angle_rad;
	Pitch1.target_pos = Pitch1_Motor.output_total_angle_rad;
	Pitch2.target_pos = Pitch2_Motor.output_total_angle_rad;
	Pitch3.target_pos = Pitch3_Motor.output_total_angle_rad;
	Roll1.target_pos  = Roll1_Motor.total_angle_rad;
	Roll2.target_pos  = Roll2_Motor.total_angle_rad;
}

void LockMode_Pos_Set(void)
{
	Yaw.target_pos    = Yaw.locked_pos;
	Pitch1.target_pos = Pitch1.locked_pos;
	Pitch2.target_pos = Pitch2.locked_pos;
	Pitch3.target_pos = Pitch3.locked_pos;
	Roll1.target_pos  = Roll1.locked_pos;
	Roll2.target_pos  = Roll2.locked_pos;
}

void Lock_Pos_Get(void)
{
	Yaw.locked_pos    = Yaw_Motor.total_angle_rad;
	Pitch1.locked_pos = Pitch1_Motor.output_total_angle_rad;
	Pitch2.locked_pos = Pitch2_Motor.output_total_angle_rad;
	Pitch3.locked_pos = Pitch3_Motor.output_total_angle_rad;
	Roll1.locked_pos  = Roll1_Motor.total_angle_rad;
	Roll2.locked_pos  = Roll2_Motor.total_angle_rad;
}
/*--------------------------- 目标角度获取 --------------------------------*/

/*---------------------------- 电机控制 -----------------------------------*/
static void Compensation_Get(void)
{
    Arm_Gravity_Compensation(&param, Pitch1_Motor.output_total_angle_rad, Pitch2_Motor.output_total_angle_rad, 
                                     Pitch3_Motor.output_total_angle_rad, &Tor_Comp);
}

void Motor_Control(void)
{
	Motor_PID_Calc();
	Compensation_Get();
	GM6020_Control(Yaw.pid_speed.pos_out);
	M2006_Control(Pitch3.pid_speed.pos_out + Tor_Comp.Pitch3);
	M3508_Control(Pitch1.pid_speed.pos_out + Tor_Comp.Pitch1, Pitch2.pid_speed.pos_out + Tor_Comp.Pitch2, Roll1.pid_speed.pos_out, Roll2.pid_speed.pos_out); 
}
/*---------------------------- 电机控制 -----------------------------------*/
