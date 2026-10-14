#include "Motor_Control.h"
#include "pid.h"
#include "arm_gravity_compensation.h"

pid_t Yaw_Motor_PID, Pitch1_Motor_PID, Pitch2_Motor_PID, Pitch3_Motor_PID, Roll1_Motor_PID, Roll2_Motor_PID;
float Yaw_Motor_Target_Pos;
float Pitch1_Motor_Target_Pos;
float Pitch2_Motor_Target_Pos;
float Pitch3_Motor_Target_Pos;
float Roll1_Motor_Target_Pos;
float Roll2_Motor_Target_Pos;

float Yaw_Motor_Lock_Pos;
float Pitch1_Motor_Lock_Pos;
float Pitch2_Motor_Lock_Pos;
float Pitch3_Motor_Lock_Pos;
float Roll1_Motor_Lock_Pos;
float Roll2_Motor_Lock_Pos;

Arm_Gravity_Torque_t Tor_Comp;
Arm_Gravity_Param_t param =
{
    .link =
    {
        { .loading = PITCH1_LOADING, .link_len = PITCH1_2_LENGTH, .cm_distance = PITCH1_Z1_DISTANCE, .init_angle = PITCH1_INIT_ANGLE },
        { .loading = PITCH2_LOADING, .link_len = PITCH2_3_LENGTH, .cm_distance = PITCH2_Z2_DISTANCE, .init_angle = PITCH1_2_INIT_ANGLE },
        { .loading = PITCH3_LOADING, .link_len = 0.000f, .cm_distance = PITCH3_Z3_DISTANCE, .init_angle = PITCH2_3_INIT_ANGLE },
    }
};

/*---------------------------- PID初始化 -----------------------------------*/
void Motor_PID_Init(void)
{
	PID_Improve_Param_Init(&Yaw_Motor_PID, GM6020_MAX_TORQUE, GM6020_MAX_TORQUE/10.0f, 0.0f, 8.0f, 0.0f, 0.35f);
	PID_Improve_Param_Init(&Pitch1_Motor_PID, M3508_MAX_TORQUE, M3508_MAX_TORQUE/10.0f, 0.0f, 8.0f, 0.0f, 0.35f);
	PID_Improve_Param_Init(&Pitch2_Motor_PID, M3508_MAX_TORQUE, M3508_MAX_TORQUE/10.0f, 0.0f, 8.0f, 0.0f, 0.35f);
	PID_Improve_Param_Init(&Pitch3_Motor_PID, M2006_MAX_TORQUE, M2006_MAX_TORQUE/10.0f, 0.0f, 1.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Roll1_Motor_PID, M3508_MAX_TORQUE, M3508_MAX_TORQUE/10.0f, 0.0f, 1.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Roll2_Motor_PID, M3508_MAX_TORQUE, M3508_MAX_TORQUE/10.0f, 0.0f, 1.0f, 0.0f, 0.0f);
}
/*---------------------------- PID初始化 -----------------------------------*/

/*----------------------------- PID计算 -----------------------------------*/
void Motor_PID_Calc(void)
{
	PID_Improve_Calc(&Yaw_Motor_PID, Yaw_Motor.total_angle_rad, Yaw_Motor.speed_rad, Yaw_Motor_Target_Pos);
	PID_Improve_Calc(&Pitch1_Motor_PID, Pitch1_Motor.output_total_angle_rad, Pitch1_Motor.output_speed_rad, Pitch1_Motor_Target_Pos);
	PID_Improve_Calc(&Pitch2_Motor_PID, Pitch2_Motor.output_total_angle_rad, Pitch2_Motor.output_speed_rad, Pitch2_Motor_Target_Pos);
	PID_Improve_Calc(&Pitch3_Motor_PID, Pitch3_Motor.output_total_angle_rad, Pitch3_Motor.output_speed_rad, Pitch3_Motor_Target_Pos);
	PID_Improve_Calc(&Roll1_Motor_PID, Roll1_Motor.output_total_angle_rad, Roll1_Motor.output_speed_rad, Roll1_Motor_Target_Pos);
	PID_Improve_Calc(&Roll2_Motor_PID, Roll2_Motor.output_total_angle_rad, Roll2_Motor.output_speed_rad, Roll2_Motor_Target_Pos);
}
/*----------------------------- PID计算 -----------------------------------*/

/*--------------------------- 目标角度获取 --------------------------------*/
void FreeMode_Pos_Set(void)
{
	Yaw_Motor_Target_Pos = Yaw_Motor.total_angle_rad;
	Pitch1_Motor_Target_Pos = Pitch1_Motor.output_total_angle_rad;
	Pitch2_Motor_Target_Pos = Pitch2_Motor.output_total_angle_rad;
	Pitch3_Motor_Target_Pos = Pitch3_Motor.output_total_angle_rad;
	Roll1_Motor_Target_Pos = Roll1_Motor.output_total_angle_rad;
	Roll2_Motor_Target_Pos = Roll2_Motor.output_total_angle_rad;
}

void LockMode_Pos_Set(void)
{
	Yaw_Motor_Target_Pos = Yaw_Motor_Lock_Pos;
	Pitch1_Motor_Target_Pos = Pitch1_Motor_Lock_Pos;
	Pitch2_Motor_Target_Pos = Pitch2_Motor_Lock_Pos;
	Pitch3_Motor_Target_Pos = Pitch3_Motor_Lock_Pos;
	Roll1_Motor_Target_Pos = Roll1_Motor_Lock_Pos;
	Roll2_Motor_Target_Pos = Roll2_Motor_Lock_Pos;
}

void Lock_Pos_Get(void)
{
	Yaw_Motor_Lock_Pos = Yaw_Motor.total_angle_rad;
	Pitch1_Motor_Lock_Pos = Pitch1_Motor.output_total_angle_rad;
	Pitch2_Motor_Lock_Pos = Pitch2_Motor.output_total_angle_rad;
	Pitch3_Motor_Lock_Pos = Pitch3_Motor.output_total_angle_rad;
	Roll1_Motor_Lock_Pos = Roll1_Motor.output_total_angle_rad;
	Roll2_Motor_Lock_Pos = Roll2_Motor.output_total_angle_rad;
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
	GM6020_Control(Yaw_Motor_PID.pos_out);
//	M2006_Control(Pitch3_Motor_PID.pos_out);
//	M3508_Control(Pitch1_Motor_PID.pos_out, Pitch2_Motor_PID.pos_out, Roll1_Motor_PID.pos_out, Roll2_Motor_PID.pos_out);
//	GM6020_Control(0);
//	M2006_Control(0);
	M3508_Control(0, Pitch2_Motor_PID.pos_out + Tor_Comp.Pitch2, 0, 0);	// Pitch1_Motor_PID.pos_out + Tor_Comp.Pitch1, Pitch2_Motor_PID.pos_out + Tor_Comp.Pitch2
}
/*---------------------------- 电机控制 -----------------------------------*/
