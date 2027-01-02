#include "motor_config.h"
#include "motor_data.h"
#include "bsp_usart.h"

M2006_motor_measure_t Roll2_Motor, Clamp_Motor;
DM4310_Pack_t Pitch3_Motor, Roll1_Motor;
DM4340_Pack_t Yaw_Motor, Pitch2_Motor;
DM8009_Pack_t Pitch1_Motor;
Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2, Clamp;

/*----------------------------------------------- PID初始化 -----------------------------------------------*/
static void Motor_PID_Init(void)
{
    // 达妙电机
    PID_Improve_Param_Init(&Yaw.pid,    12.0f, 0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
    PID_Improve_Param_Init(&Pitch1.pid, 20.0f, 0.1f, 0.0f, 10.0f, 0.0f, 1.0f);
    PID_Improve_Param_Init(&Pitch2.pid, 12.0f, 0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
    PID_Improve_Param_Init(&Pitch3.pid, 5.0f,  0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
    PID_Improve_Param_Init(&Roll1.pid,  3.0f,  0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
    
    // M2006
    PID_Param_Init(&Roll2.pid_pos, POSITION_PID, 1.0f, 0.1f, 0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Roll2.pid_spe, POSITION_PID, 1.0f, 0.1f, 0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Clamp.pid_pos, POSITION_PID, 1.0f, 0.1f, 0.0f, 0.0f, 0.0f);
    PID_Param_Init(&Clamp.pid_spe, POSITION_PID, 1.0f, 0.1f, 0.0f, 0.0f, 0.0f);
}
/*----------------------------------------------- PID初始化 -----------------------------------------------*/

/*---------------------------------------------- 外部调用接口 -----------------------------------------------*/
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
/*---------------------------------------------- 外部调用接口 -----------------------------------------------*/
