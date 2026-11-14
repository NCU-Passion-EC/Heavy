#include "motor_control.h"
#include "motor_config.h"

static void Motor_PID_Calc(void)
{
    PID_Calc(&LF_Wheel.pid, LF_Wheel_Motor.speed_rpm, LF_Wheel.target_spe);
    PID_Calc(&RF_Wheel.pid, RF_Wheel_Motor.speed_rpm, RF_Wheel.target_pos);
    PID_Calc(&RR_Wheel.pid, RR_Wheel_Motor.speed_rpm, RR_Wheel.target_spe);
    PID_Calc(&LR_Wheel.pid, LR_Wheel_Motor.speed_rpm, LR_Wheel.target_pos);

    PID_Calc(&L_Rise.pid_pos, L_Rise_Motor.output_total_angle_rad, L_Rise.target_pos);
    PID_Calc(&L_Rise.pid_spe, L_Rise_Motor.output_speed_rad,       L_Rise.pid_pos.pos_out);
    PID_Calc(&R_Rise.pid_pos, R_Rise_Motor.output_total_angle_rad, R_Rise.target_pos);
    PID_Calc(&R_Rise.pid_spe, R_Rise_Motor.output_speed_rad,       R_Rise.pid_pos.pos_out);
}

void Motor_Control(void)
{
    Motor_PID_Calc();
	Wheel_Speed_Control(LF_Wheel.pid.pos_out, RF_Wheel.pid.pos_out, RR_Wheel.pid.pos_out, LR_Wheel.pid.pos_out);
    Rise_Torque_Control(L_Rise.pid_spe.pos_out, R_Rise.pid_spe.pos_out);

    BSP_CAN_Tx_Process();
}
