#include "motor_config.h"
#include <math.h>
#include "bsp_usart.h"
#include "esp32_receive.h"
#include "mode_manager.h"

M2006_motor_measure_t Roll2_Motor, Clamp_Motor;
DM4310_Pack_t Pitch3_Motor, Roll1_Motor;
DM4340_Pack_t Yaw_Motor, Pitch2_Motor;
DM8009_Pack_t Pitch1_Motor;
Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2, Clamp;

static float resistance_threshold[7] = {5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 1.0f, 1.0f};  // 阻力阈值，用来判断是不是撞到东西了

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

/*----------------------------------------------- 二阶阻尼平滑 -----------------------------------------------*/
typedef struct {
    float pos;   // 平滑后的指令（喂给 PID 的目标）
    float vel;   // 内部速度状态
} RefSmooth_t;

static RefSmooth_t yaw_ref, pitch1_ref, pitch2_ref, pitch3_ref, roll1_ref, roll2_ref, clamp_ref;

#define T_S      0.002f
#define WN       10.0f        // 自然频率 rad/s：调响应快慢
#define A_MAX    20.0f        // 最大加速度 rad/s^2  ——  最大加速度
#define V_MAX    1.0f         // 最大速度   rad/s   —— 最大速度

static float Damp_Smooth(float target, RefSmooth_t *ref)
{
    float err = target - ref->pos;

    // 虚拟 PD 弹簧：临界阻尼 => Kp = WN^2, Kd = 2*WN（不过冲）
    float acc = WN*WN*err - 2.0f*WN*ref->vel;

    // 限加速度：护机械的核心，冲击直接由它封顶
    if (acc >  A_MAX) acc =  A_MAX;
    if (acc < -A_MAX) acc = -A_MAX;

    ref->vel += acc * T_S;

    // 限速度
    if (ref->vel >  V_MAX) ref->vel =  V_MAX;
    if (ref->vel < -V_MAX) ref->vel = -V_MAX;

    ref->pos += ref->vel * T_S;

    // 到位吸附：只吃掉浮点残差，不能变成一次阶跃。
    // 门限必须远小于限速步长 V_MAX*T_S（2e-3 rad）：曾经写成 0.5 rad，
    // 实测在残余 0.069 rad 时吸附，一拍就走完 34 倍于限速的距离，
    // 前面辛苦加的加速度/速度限幅在最后一拍全被绕过去了。
    if (fabsf(err) < 1e-3f && fabsf(ref->vel) < 1e-2f) 
    {
        ref->pos = target;
        ref->vel = 0.0f;
    }

    return ref->pos;
}
/*----------------------------------------------- 二阶阻尼平滑 -----------------------------------------------*/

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
    if(Yaw_Motor.Tor > resistance_threshold[0]) Yaw.target_pos    = Yaw_Motor.Pos_Total;
    else Yaw.target_pos    = Damp_Smooth(Remote_Pack.arm_angle.angle[0], &yaw_ref);
    
    if(Pitch1_Motor.Tor > resistance_threshold[1]) Pitch1.target_pos = Pitch1_Motor.Pos_Total;
    else Pitch1.target_pos = Damp_Smooth(Remote_Pack.arm_angle.angle[1], &pitch1_ref);

    if(Pitch2_Motor.Tor > resistance_threshold[2]) Pitch2.target_pos = Pitch2_Motor.Pos_Total;
    else Pitch2.target_pos = Damp_Smooth(Remote_Pack.arm_angle.angle[2], &pitch2_ref);

    if(Pitch3_Motor.Tor > resistance_threshold[3]) Pitch3.target_pos = Pitch3_Motor.Pos_Total;
    else Pitch3.target_pos = Damp_Smooth(Remote_Pack.arm_angle.angle[3], &pitch3_ref);
    
    if(Roll1_Motor.Tor > resistance_threshold[4]) Roll1.target_pos  = Roll1_Motor.Pos_Total;
    else Roll1.target_pos  = Damp_Smooth(Remote_Pack.arm_angle.angle[4], &roll1_ref);

    if(Roll2_Motor.output_torque > resistance_threshold[5]) Roll2.target_pos = Roll2_Motor.output_total_angle_rad;
    else Roll2.target_pos  = Damp_Smooth(Remote_Pack.arm_angle.angle[5], &roll2_ref);

    if(Clamp_Motor.output_torque > resistance_threshold[6]) Clamp.target_pos = Clamp_Motor.output_total_angle_rad;
    else Clamp.target_pos  = Damp_Smooth(Remote_Pack.arm_angle.angle[6], &clamp_ref);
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