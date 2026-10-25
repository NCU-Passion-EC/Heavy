#include "motor_config.h"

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
