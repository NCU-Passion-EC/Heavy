#include "motor_control.h"
#include "motor_config.h"
#include "communication.h"

static void Motor_PID_Calc(void)
{
    PID_Calc(&LF_Wheel.pid, LF_Wheel_Motor.speed_rpm, LF_Wheel.target_spe);
    PID_Calc(&RF_Wheel.pid, RF_Wheel_Motor.speed_rpm, RF_Wheel.target_spe);
    PID_Calc(&RR_Wheel.pid, RR_Wheel_Motor.speed_rpm, RR_Wheel.target_spe);
    PID_Calc(&LR_Wheel.pid, LR_Wheel_Motor.speed_rpm, LR_Wheel.target_spe);

    PID_Improve_Calc(&L_Rise.pid, L_Rise_Motor.Pos_Total, L_Rise_Motor.Vel, L_Rise.target_pos);
    PID_Improve_Calc(&R_Rise.pid, R_Rise_Motor.Pos_Total, R_Rise_Motor.Vel, R_Rise.target_pos);
}

void Motor_Control(void)
{
    Motor_PID_Calc();
	Wheel_Speed_Control(LF_Wheel.pid.pos_out, RF_Wheel.pid.pos_out, RR_Wheel.pid.pos_out, LR_Wheel.pid.pos_out);
    L_Rise_Torque_Control(L_Rise.pid_spe.pos_out);
    R_Rise_Torque_Control(R_Rise.pid_spe.pos_out);

    Chassis_Referee_Data_Send();

    BSP_CAN_Tx_Process();
}
