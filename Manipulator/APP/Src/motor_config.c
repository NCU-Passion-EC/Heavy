#include "motor_config.h"
#include "bsp_usart.h"
#include "esp32_receive.h"
#include "mode_manager.h"

#define POS_INCREMENT 0.005f

M2006_motor_measure_t Roll2_Motor, Clamp_Motor;
DM4310_Pack_t Pitch3_Motor, Roll1_Motor;
DM4340_Pack_t Yaw_Motor, Pitch2_Motor;
DM8009_Pack_t Pitch1_Motor;
Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2, Clamp;

static float resistance_threshold[7] = {5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 1.0f, 1.0f};

/*----------------------------------------------- PID初始化 -----------------------------------------------*/
static void Motor_PID_Init(void)
{
    // 达妙电机
    PID_Improve_Param_Init(&Yaw.pid,    12.0f, 0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
    PID_Improve_Param_Init(&Pitch1.pid, 20.0f, 0.1f, 0.0f, 5.0f, 0.0f, 0.0f);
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

/*----------------------------------------------- 目标值设置 -----------------------------------------------*/
// 电机目标角初始化为当前角度，防止上电后摆动引发事故
static void Motor_Target_Init(void)
{
    Yaw.target_pos    = Yaw_Motor.Pos_Total;
    Pitch1.target_pos = Pitch1_Motor.Pos_Total;
    Pitch2.target_pos = Pitch2_Motor.Pos_Total;
    Pitch3.target_pos = Pitch3_Motor.Pos_Total;
    Roll1.target_pos  = Roll1_Motor.Pos_Total;
    Roll2.target_pos  = Roll2_Motor.output_total_angle_rad;
    Clamp.target_pos  = Clamp_Motor.output_total_angle_rad;
}
static void StopMode_Target_Set(void)
{
    Motor_Target_Init();    // 让目标角度等于当前角度
}

static void CustomMode_Target_Set(void)
{
    // 这部分工况有点复杂，暂时先这样写，后续再进一步考虑
    if(Yaw_Motor.Tor > resistance_threshold[0]) Yaw.target_pos    = Yaw_Motor.Pos_Total;
    else Yaw.target_pos    += (Yaw.target_pos    > Remote_Pack.arm_angle.angle[0] ? -POS_INCREMENT : +POS_INCREMENT);
    
    if(Pitch1_Motor.Tor > resistance_threshold[1]) Pitch1.target_pos = Pitch1_Motor.Pos_Total;
    else Pitch1.target_pos += (Pitch1.target_pos > Remote_Pack.arm_angle.angle[1] ? -POS_INCREMENT : +POS_INCREMENT);

    if(Pitch2_Motor.Tor > resistance_threshold[2]) Pitch2.target_pos = Pitch2_Motor.Pos_Total;
    else Pitch2.target_pos += (Pitch2.target_pos > Remote_Pack.arm_angle.angle[2] ? -POS_INCREMENT : +POS_INCREMENT);

    if(Pitch3_Motor.Tor > resistance_threshold[3]) Pitch3.target_pos = Pitch3_Motor.Pos_Total;
    else Pitch3.target_pos += (Pitch3.target_pos > Remote_Pack.arm_angle.angle[3] ? -POS_INCREMENT : +POS_INCREMENT);
    
    if(Roll1_Motor.Tor > resistance_threshold[4]) Roll1.target_pos  = Roll1_Motor.Pos_Total;
    else Roll1.target_pos  += (Roll1.target_pos  > Remote_Pack.arm_angle.angle[4] ? -POS_INCREMENT : +POS_INCREMENT);

    if(Roll2_Motor.output_torque > resistance_threshold[5]) Roll2.target_pos = Roll2_Motor.output_total_angle_rad;
    else Roll2.target_pos  += (Roll2.target_pos  > Remote_Pack.arm_angle.angle[5] ? -POS_INCREMENT : +POS_INCREMENT);

    if(Clamp_Motor.output_torque > resistance_threshold[6]) Clamp.target_pos = Clamp_Motor.output_total_angle_rad;
    else Clamp.target_pos  += (Clamp.target_pos  > Remote_Pack.arm_angle.angle[6] ? -POS_INCREMENT : +POS_INCREMENT);
}
static void HandleMode_Target_Set(void)
{
    float remote_scale = Remote_Input_Get_Scale();
    Yaw.target_pos    += Esp32_Pack.key.rb    * remote_scale * 0.001f;
    Yaw.target_pos    -= Esp32_Pack.key.lb    * remote_scale * 0.001f;

    Pitch3.target_pos += Esp32_Pack.key.up    * remote_scale * 0.001f;
    Pitch3.target_pos -= Esp32_Pack.key.down  * remote_scale * 0.001f;

    Clamp.target_pos  += Esp32_Pack.key.rt    * remote_scale * 0.001f;
    Clamp.target_pos  -= Esp32_Pack.key.lt    * remote_scale * 0.001f;

    Pitch1.target_pos += Esp32_Pack.rc.std_ry * remote_scale * 0.001f;
    Pitch2.target_pos += Esp32_Pack.rc.std_ly * remote_scale * 0.001f;
    Roll1.target_pos  += Esp32_Pack.rc.std_rx * remote_scale * 0.001f;
    Roll2.target_pos  += Esp32_Pack.rc.std_lx * remote_scale * 0.001f;
}
static void Motor_Target_Update(void)
{
    switch(Mode_Get())
    {
        case STOP_MODE:
            StopMode_Target_Set();
            break;
        case CUSTOM_MODE:
            CustomMode_Target_Set();
            break;
        case HANDLE_MODE:
            HandleMode_Target_Set();
            break;
        default: break;
    }
}
/*----------------------------------------------- 目标值设置 -----------------------------------------------*/

/*---------------------------------------------- 外部调用接口 -----------------------------------------------*/
void Motor_Config_Init(void)
{
    Motor_PID_Init();
    Motor_Target_Init();
}

void Motor_Config_Update(void)
{
    Remote_Input_Scale_Update();
    Motor_Target_Update();
}
/*---------------------------------------------- 外部调用接口 -----------------------------------------------*/