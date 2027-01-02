#include "motor_config.h"
#include "motor_data.h"
#include "bsp_usart.h"
#include "pid.h"

M3508_motor_measure_t LF_Wheel_Motor, RF_Wheel_Motor, RR_Wheel_Motor, LR_Wheel_Motor, F_Rise_Motor, RM_Rise_Motor, LM_Rise_Motor, RR_Rise_Motor, LR_Rise_Motor;
DM4310_Pack_t Yaw_Motor;	// Yaw电机和双板通信在同一路CAN上，底盘可以直接读取电机数据
Motor_Config_t LF_Wheel, RF_Wheel, RR_Wheel, LR_Wheel, F_Rise, RM_Rise, LM_Rise, RR_Rise, LR_Rise;
pid_t FollowMode_PID;

/* -------------------------------------- PID参数相关 ----------------------------------------------*/
static void Motor_PID_Init(void)
{
	PID_Param_Init(&LF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RF_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&RR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);
    PID_Param_Init(&LR_Wheel.pid, POSITION_PID, 10000, 1000, 5, 0, 0);

	PID_Param_Init(&F_Rise.pid,  POSITION_PID, 10000, 1000, 1, 0, 0);
	PID_Param_Init(&RM_Rise.pid, POSITION_PID, 10000, 1000, 1, 0, 0);
	PID_Param_Init(&LM_Rise.pid, POSITION_PID, 10000, 1000, 1, 0, 0);
	PID_Param_Init(&RR_Rise.pid, POSITION_PID, 10000, 1000, 1, 0, 0);
	PID_Param_Init(&LR_Rise.pid, POSITION_PID, 10000, 1000, 1, 0, 0);

    PID_Param_Init(&FollowMode_PID, POSITION_PID, 4000, 500, 1, 0, 0);
}
/* -------------------------------------- PID参数相关 ----------------------------------------------*/

void Motor_Config_Init(void)
{
	Motor_PID_Init();
	Motor_Target_Init();
}

void Motor_Config_Update(void)
{
    Remote_Input_Scale_Update();
    Motor_Data_Update();
}
