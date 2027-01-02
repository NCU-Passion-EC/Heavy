#include "motor_control.h"
#include "motor_config.h"
#include "motor_data.h"
#include "communication.h"

static void Motor_PID_Calc(void)
{
    PID_Calc(&LF_Wheel.pid, LF_Wheel_Motor.speed_rpm, LF_Wheel.target_spe);
    PID_Calc(&RF_Wheel.pid, RF_Wheel_Motor.speed_rpm, RF_Wheel.target_spe);
    PID_Calc(&RR_Wheel.pid, RR_Wheel_Motor.speed_rpm, RR_Wheel.target_spe);
    PID_Calc(&LR_Wheel.pid, LR_Wheel_Motor.speed_rpm, LR_Wheel.target_spe);

    PID_Calc(&F_Rise.pid,  F_Rise_Motor.speed_rpm, F_Rise.target_spe);
    PID_Calc(&RM_Rise.pid, RM_Rise_Motor.speed_rpm, RM_Rise.target_spe);
    PID_Calc(&LM_Rise.pid, LM_Rise_Motor.speed_rpm, LM_Rise.target_spe);
    PID_Calc(&RR_Rise.pid, RR_Rise_Motor.speed_rpm, RR_Rise.target_spe);
    PID_Calc(&LR_Rise.pid, LR_Rise_Motor.speed_rpm, LR_Rise.target_spe);
}

void Motor_Control(void)
{
    Motor_PID_Calc();
	Wheel_Speed_Control(LF_Wheel.pid.pos_out, RF_Wheel.pid.pos_out, RR_Wheel.pid.pos_out, LR_Wheel.pid.pos_out);
    M_R_Rise_Speed_Control(RM_Rise.pid.pos_out, LM_Rise.pid.pos_out, RR_Rise.pid.pos_out, LR_Rise.pid.pos_out);
    F_Rise_Speed_Control(F_Rise.pid.pos_out);

    Chassis_Referee_Data_Send();

    BSP_CAN_Tx_Process();
}
