#include "motor_config.h"
#include "mode_manager.h"

M2006_motor_measure_t Pitch3_Motor;
M3508_motor_measure_t Pitch1_Motor, Pitch2_Motor, Roll1_Motor, Roll2_Motor;
GM6020_motor_measure_t Yaw_Motor;

Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2;

// 电机PID初始化
void Motor_PID_Init(void)
{
    PID_Param_Init(&Yaw.pid_speed,    POSITION_PID, 2.0f,    0.1f,  0.25f, 0.0f, 0.1f);
    PID_Param_Init(&Yaw.pid_pos,      POSITION_PID, 10.0f,   0.1f,  20.0f, 0.0f, 6.0f);
                                                                    
    PID_Param_Init(&Pitch1.pid_speed, POSITION_PID, 4.0f,    0.1f,  0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Pitch1.pid_pos,   POSITION_PID, 10.0f,   0.1f,  0.0f, 0.0f, 0.0f);
                                                                    
    PID_Param_Init(&Pitch2.pid_speed, POSITION_PID, 4.0f,    0.1f,  0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Pitch2.pid_pos,   POSITION_PID, 10.0f,   0.1f,  0.0f, 0.0f, 0.0f);
                                                                    
    PID_Param_Init(&Pitch3.pid_speed, POSITION_PID, 1.5f,    0.1f,  0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Pitch3.pid_pos,   POSITION_PID, 10.0f,   0.1f,  0.0f, 0.0f, 0.0f);
                                                                    
    PID_Param_Init(&Roll1.pid_speed,  POSITION_PID, 1.0f,   0.1f,  0.2f, 0.0f, 0.05f);
    PID_Param_Init(&Roll1.pid_pos,    POSITION_PID, 10.0f,   0.1f,  70.0f, 0.0f, 6.0f);
                                                                    
    PID_Param_Init(&Roll2.pid_speed,  POSITION_PID, 1.0f,   0.1f,  0.05f, 0.0f, 0.0f);
    PID_Param_Init(&Roll2.pid_pos,    POSITION_PID, 10.0f,   0.1f,  70.0f, 0.0f, 7.0f);
}

/*--------------------------- 目标角度设置 --------------------------------*/
static void FreeMode_Pos_Set(void)
{
	Yaw.target_pos    = Yaw_Motor.total_angle_rad;
	Pitch1.target_pos = Pitch1_Motor.output_total_angle_rad;
	Pitch2.target_pos = Pitch2_Motor.output_total_angle_rad;
	Pitch3.target_pos = Pitch3_Motor.output_total_angle_rad;
	Roll1.target_pos  = Roll1_Motor.total_angle_rad;
	Roll2.target_pos  = Roll2_Motor.total_angle_rad;
}
static void LockMode_Pos_Set(void)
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
void Motor_Target_Update(void)
{
    // 根据当前模式对电机目标位置进行赋值
    switch(Mode_GetCurrentMode())
    {
        case FREE_MODE:     // 自由模式
            FreeMode_Pos_Set();
            break;
        case LOCK_MODE:     // 锁定模式
            LockMode_Pos_Set();
            break;
        default:
            break;
    }
}
/*--------------------------- 目标角度设置 --------------------------------*/
