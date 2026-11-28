#include "motor_config.h"
#include "M2006.h"
#include "motor_control.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include "communication.h"
#include <stddef.h>

#define PI 3.14159265358979323846f
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))

// 电机例化
DM4310_Pack_t Yaw_Motor, Pitch_Motor, Dial_Motor;
M3508_motor_measure_t Friction_Motor_L1, Friction_Motor_R1, Friction_Motor_M1, Friction_Motor_L2, Friction_Motor_R2, Friction_Motor_M2;
M2006_motor_measure_t Track_Motor, Clamp_Motor;
Motor_Config_t L1Friction, R1Friction, M1Friction, L2Friction, R2Friction, M2Friction, Track, Clamp, Yaw, Pitch, Dial;

// 以下变量本来可以设为static，但是为了方便调参，还是设为全局变量
// pid结构体
pid_t Friction_Motor_L1_Speed_PID,Friction_Motor_R1_Speed_PID,Friction_Motor_M1_Speed_PID; //摩擦轮PID
pid_t Friction_Motor_L2_Speed_PID,Friction_Motor_R2_Speed_PID,Friction_Motor_M2_Speed_PID;
pid_t Dial_Motor_Pos_PID; //拨盘PID
pid_t Gimbal_InitMode_Yaw_PID,Gimbal_SeparationMode_Yaw_PID,Gimbal_FollowMode_Yaw_PID,Gimbal_AutoAimMode_Yaw_PID;         //Yaw轴位置控制PID结构体
pid_t Gimbal_InitMode_Pitch_PID,Gimbal_SeparationMode_Pitch_PID,Gimbal_FollowMode_Pitch_PID,Gimbal_AutoAimMode_Pitch_PID; //Pitch轴位置控制PID结构体
pid_t Track_Motor_PID,Clamp_Motor_PID; //取头机构PID结构体
// 电机目标值设置变量
static float Dial_Target_Pos, Yaw_Target_Pos, Pitch_Target_Pos;
static float Friction_First_Target_Speed, Friction_Second_Target_Speed;
static float L1Friction_Target_Speed, R1Friction_Target_Speed, M1Friction_Target_Speed;
static float L2Friction_Target_Speed, R2Friction_Target_Speed, M2Friction_Target_Speed;
static float Track_Target_Speed, Clamp_Target_Speed;
static float Dial_Magazine_Pos[DIAL_CAPACITY+1];//拨盘弹槽位置
static float Dial_Magazine_Init_Pos;            //拨盘上电选择的初始位置
static uint8_t Dial_Init_Flag;                  //拨盘初始位置是否已经根据电机反馈计算过

/* -------------------------------------- PID参数相关 ----------------------------------------------*/
static void Gimbal_PID_Init(void)
{
    /* ---------------------初始化模式----------------------*/
	PID_Improve_Param_Init(&Gimbal_InitMode_Yaw_PID,          6.8,   0.2f,  15.5,    25,  0.01f, 0.5f);
    PID_Improve_Param_Init(&Gimbal_InitMode_Pitch_PID,        6.8,   0.2,   15.5,    18,  0.2f,  0.25f);
	/* ---------------------分离模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_SeparationMode_Yaw_PID,    6.8,   0.2f,  500.5,   35,  0.01f, 1.9f);
    // PID_Improve_Param_Init(&Gimbal_SeparationMode_Pitch_PID,  6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
	PID_Improve_Param_Init(&Gimbal_SeparationMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);
    /* ---------------------跟随模式------------------------*/
	PID_Improve_Param_Init(&Gimbal_FollowMode_Yaw_PID,        6.8,   0.35f, 600.0f,  35,  0.1f,  2.8f);
    // PID_Improve_Param_Init(&Gimbal_FollowMode_Pitch_PID,      6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_FollowMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);
	/* ---------------------自瞄模式------------------------*/
	// PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,       6.9,   0.2f,  2700.0f, 120, 0.02f, 5.5);
    // PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,     6.9,   1.4f,  1400.0f, 70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_AutoAimMode_Yaw_PID,       6.8,   0.35f, 600.0f,  35,  0.1f,  2.8f);
    // PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,     6.8,   0.6f,  600.0f,  70,  4.2f,  6.0f);
    PID_Improve_Param_Init(&Gimbal_AutoAimMode_Pitch_PID,      6.8,   0.6f,  600.0f,  20,  0.0f,  2.0f);

    //摩擦轮电机PID初始化
    //第一级
    PID_Param_Init(&Friction_Motor_L1_Speed_PID,POSITION_PID,16384,1200,13,0,0);	
    PID_Param_Init(&Friction_Motor_R1_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    PID_Param_Init(&Friction_Motor_M1_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    //第二级
    PID_Param_Init(&Friction_Motor_L2_Speed_PID,POSITION_PID,16384,1200,13,0,0);	
    PID_Param_Init(&Friction_Motor_R2_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    PID_Param_Init(&Friction_Motor_M2_Speed_PID,POSITION_PID,16384,1200,13,0,0);
    //拨盘电机PID初始化	
    PID_Improve_Param_Init(&Dial_Motor_Pos_PID, 7.0f, 1.0f, 0.0f, 30, 0, 0.05);

    //取头机构电机PID初始化
    PID_Param_Init(&Track_Motor_PID,POSITION_PID,10000,1000,1,0,0);
	PID_Param_Init(&Clamp_Motor_PID,POSITION_PID,10000,1000,1,0,0);
}

static void Motor_PID_Init(void)
{
    Gimbal_PID_Init();
    Dial.ppid      = &Dial_Motor_Pos_PID;
    Yaw.ppid       = &Gimbal_InitMode_Yaw_PID;
    Pitch.ppid     = &Gimbal_InitMode_Pitch_PID;

    L1Friction.ppid = &Friction_Motor_L1_Speed_PID;
    R1Friction.ppid = &Friction_Motor_R1_Speed_PID;
    M1Friction.ppid = &Friction_Motor_M1_Speed_PID;

    L2Friction.ppid = &Friction_Motor_L2_Speed_PID;
    R2Friction.ppid = &Friction_Motor_R2_Speed_PID;
    M2Friction.ppid = &Friction_Motor_M2_Speed_PID;

    Track.ppid = &Track_Motor_PID;
	Clamp.ppid = &Clamp_Motor_PID;
}

static void Motor_PID_Update(void)
{
    if(Gimbal_Mode_Get() == INIT_MODE)
    {
        Yaw.ppid   = &Gimbal_InitMode_Yaw_PID;
        Pitch.ppid = &Gimbal_InitMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == SEPARATION_MODE)
    {
        Yaw.ppid   = &Gimbal_SeparationMode_Yaw_PID;
        Pitch.ppid = &Gimbal_SeparationMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == FOLLOW_MODE)
    {
        Yaw.ppid    = &Gimbal_FollowMode_Yaw_PID;
        Pitch.ppid  = &Gimbal_FollowMode_Pitch_PID;
    }
    else if(Gimbal_Mode_Get() == AUTO_AIM_ARMOR_MODE)
    {
        Yaw.ppid    = &Gimbal_AutoAimMode_Yaw_PID;
        Pitch.ppid  = &Gimbal_AutoAimMode_Pitch_PID;
    }
}
/* -------------------------------------- PID参数相关 ----------------------------------------------*/

/* ----------------------------------- 拨盘上电目标角度获取 ----------------------------------------*/
/* 角度归一化：把任意角度约束到 [-PI, PI] */
static float angleNormalize(float ang)
{
    while (ang >  PI) ang -= 2.0f * PI;
    while (ang < -PI) ang += 2.0f * PI;
    return ang;
}
/**
  * @brief		拨盘弹槽位置获取
  * @param[in]	n:等分份数  x:已知某一个等分点角度 
  * @param[out]	outArr:存储结果数组(容量≥n)
  * @retval		none
*/
static void Dial_Magazine_Pos_Get(uint16_t n, float x, float* arr)
{
    if(n <= 1 || arr == NULL) return;
    float step = (2.0f * PI) / (float)n;
    //生成所有等分点
    for(uint8_t i = 0; i < n; i++)
    {
        float curAng = x + (float)i * step;
        arr[i+1] = angleNormalize(curAng);  // 这里用i+1是为了留出0位用于后续填充
    }
	//冒泡排序从小到大
    for(uint8_t i = 1; i < n; i++)
	{
		for(uint8_t j = 1; j < n - i; j++)
		{
			if(arr[j] > arr[j+1])   
			{
				float tmp = arr[j];
				arr[j] = arr[j+1];
				arr[j+1] = tmp; 
			}
		}
	}
    arr[0] = arr[1] - step; // 当前值小于六个中的最小值时，为了不让位置跳变，这里引入一个更小的值
}
/* 拨盘弹槽初始位置选择 */
static void Dial_Magazine_Init_Pos_Choose(uint16_t n,float x,float* arr)
{
	// 安全判断
    if (arr == NULL || n <= 0) return ;

	float nearest = arr[0];	// 等于一定最小的角度
	
    // 数组已经从小到大排序，直接遍历找最后一个 < x 的值
    for (uint16_t i = 0; i < n; i++) 
	{
        if (arr[i+1] < x+0.05) //这里x+0.05是为了防止基本到达该位置了还选择下一个位置
		{
            nearest = arr[i+1]; // 不断更新，最后留下的就是最近的
        }
    }
    Dial_Magazine_Init_Pos = nearest;
}
// 上面几个函数实现在这里调用
static void Dial_Magazine_Init_Pos_Get(void)
{
    Dial_Magazine_Pos_Get(DIAL_CAPACITY,DIAL_MAGAZINE_POS,Dial_Magazine_Pos);//获取每个弹槽的位置
    Dial_Magazine_Init_Pos_Choose(DIAL_CAPACITY,Dial_Motor.Pos_Total,Dial_Magazine_Pos);//选择小于当前角度，并且离得最近的弹槽位置作为初始位置
}
/* ----------------------------------- 拨盘上电目标角度获取 ----------------------------------------*/

/* ------------------------------------- 电机目标值处理 ----------------------------------------------*/
static void Motor_Target_Init(void)
{
    // 对目标变量赋值
    Friction_First_Target_Speed  = FRICTION_FIRST_SPEED_DEFAULT;
    Friction_Second_Target_Speed = FRICTION_SECOND_SPEED_DEFAULT;
    Dial_Target_Pos        =  Dial_Magazine_Init_Pos;   //拨盘初始槽位在收到电机反馈后再计算
    Yaw_Target_Pos         =  GIMBAL_YAW_MIDDLE_ANGLE;
    Pitch_Target_Pos       =  GIMBAL_PITCH_MIDDLE_ANGLE;
    Track_Target_Speed     = 0;
    Clamp_Target_Speed     = 0;
    //上电默认目标：分离模式用中位，跟随模式用当前IMU姿态；避免结构体零初始化导致上电后往0角度冲
    //之后Gimbal_Data_Update会把非当前模式的目标同步为实际角度
    Gimbal_Target_Angle.separation_yaw   = GIMBAL_YAW_MIDDLE_ANGLE;
    Gimbal_Target_Angle.separation_pitch = GIMBAL_PITCH_MIDDLE_ANGLE;
    Gimbal_Target_Angle.follow_yaw       = Gimbal_IMU_Yaw;
    Gimbal_Target_Angle.follow_pitch     = Gimbal_IMU_Pitch;
    // 初始化目标指针变量，指向目标变量
    Dial.target      = &Dial_Target_Pos;
    Yaw.target       = &Yaw_Target_Pos;
    Pitch.target     = &Pitch_Target_Pos;

    L1Friction.target = &L1Friction_Target_Speed;
    R1Friction.target = &R1Friction_Target_Speed;
    M1Friction.target = &M1Friction_Target_Speed;

    L2Friction.target = &L2Friction_Target_Speed;
    R2Friction.target = &R2Friction_Target_Speed;
    M2Friction.target = &M2Friction_Target_Speed;

    Track.target = &Track_Target_Speed;
	Clamp.target = &Clamp_Target_Speed;
}

/* 把手动增量加到当前模式对应的目标角上：分离类模式用编码器系，跟随类模式用IMU系 */
static void Motor_Target_Add(float yaw_add, float pitch_add)
{
    switch(Gimbal_Mode_Get())
    {
        case INIT_MODE:     //初始化模式不接受手动输入，避免干扰回中
            break;
        case FOLLOW_MODE:
        case AUTO_AIM_ARMOR_MODE:
            Gimbal_Target_Angle.follow_yaw   += yaw_add;
            Gimbal_Target_Angle.follow_pitch += pitch_add;
            break;
        default:            //停止/分离/隧道模式用编码器系
            Gimbal_Target_Angle.separation_yaw   += yaw_add;
            Gimbal_Target_Angle.separation_pitch += pitch_add;
            break;
    }
}

static void Motor_Target_Update(void)
{
    //遥控断流时该系数从1.0衰减到0，避免云台/摩擦轮继续按最后一帧的量累加
    float remote_scale = Remote_Input_Get_Scale();
    //发射
    // Friction_Target_Speed += Remote_Pack.mouse.z * remote_scale / 100;   // 这个是原来单级摩擦轮调速用的，先注释掉
    // Friction_Target_Speed  = Limit_Range(Friction_Target_Speed,FRICTION_SPEED_DEFAULT-500,FRICTION_SPEED_DEFAULT+500);//限幅

    // Friction_First_Target_Speed  = FRICTION_FIRST_SPEED_DEFAULT;     // 双级摩擦轮不好像之前那样调速，要测冷热两种甚至多种工况的转速再切换
    L1Friction_Target_Speed = -Friction_First_Target_Speed * Switch_Var.Friction;
    R1Friction_Target_Speed =  Friction_First_Target_Speed * Switch_Var.Friction;
    M1Friction_Target_Speed =  Friction_First_Target_Speed * Switch_Var.Friction;

    // Friction_Second_Target_Speed = FRICTION_SECOND_SPEED_DEFAULT;    // 这里也先注释，后续调试后再改
    L2Friction_Target_Speed = -Friction_Second_Target_Speed * Switch_Var.Friction;
    R2Friction_Target_Speed =  Friction_Second_Target_Speed * Switch_Var.Friction;
    M2Friction_Target_Speed =  Friction_Second_Target_Speed * Switch_Var.Friction;

    //拨盘上电时电机可能还没有反馈，等收到第一帧反馈后再确定初始槽位，避免按0角度选槽
    if(Dial_Init_Flag == 0 && Dial_Motor.Error != 0)
    {
        Dial_Magazine_Init_Pos_Get();
        Dial_Init_Flag = 1;
    }
    //拨盘目标是绝对位置：初始槽位 + 已打弹数*单发角度
    Dial_Target_Pos        = Dial_Magazine_Init_Pos + Shoot_Heat_Data.bullet_num * DIAL_SINGLE_SHOOT_ADD_POS;
    //云台：手动增量直接累加到目标角上，限幅和最终目标的选择在Gimbal_Data_Update里完成
    if((!(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE && minipc_rx.state_flag==1)) || Gimbal_Mode_Get() != STOP_MODE)
    {
        switch(Control_Mode)
        {
            case MOUSEKEY_CONTROL:   //键鼠
                if(Gimbal_Mode_Get() == SEPARATION_MODE)    // 这个分离模式下底盘动不了，键位被分给云台微调了
                {
                    // 这里用 if/else if 防止不小心两个键都按下导致冲突
                    if(Remote_Pack.key.press_w)
                        Motor_Target_Add(0, -0.00005f);
                    else if(Remote_Pack.key.press_s)
                        Motor_Target_Add(0, 0.00005f);

                    if(Remote_Pack.key.press_a)
                        Motor_Target_Add(0.00005f, 0);
                    else if(Remote_Pack.key.press_d)
                        Motor_Target_Add(-0.00005f, 0);
                }
                else if(Gimbal_Mode_Get() == TAKEHEAD_MODE) // 键鼠控制下底盘依旧可以通过a/d来左右平移，但是不能前后动
                {
                    if(Remote_Pack.key.press_w)
                    Track_Target_Speed = TRACK_SPEED_DEFAULT;
                    else if(Remote_Pack.key.press_s)
                        Track_Target_Speed = -TRACK_SPEED_DEFAULT;
                    else Track_Target_Speed = 0;

                    if(Remote_Pack.key.press_q)
                        Clamp_Target_Speed = CLAMP_SPEED_DEFAULT;
                    else if(Remote_Pack.key.press_e)
                        Clamp_Target_Speed = -CLAMP_SPEED_DEFAULT;
                    else Clamp_Target_Speed = 0;
                    break;
                }
                Motor_Target_Add(-Remote_Pack.mouse.x * remote_scale / 2500.0f, -Remote_Pack.mouse.y * remote_scale / 2500.0f);
                break;
            case SHOOT_CONTROL:
            case REMOTE_CONTROL:
                Motor_Target_Add(-Remote_Pack.rc.std_ch0 * remote_scale * 0.001f * 6.28f, -Remote_Pack.rc.std_ch1 * remote_scale * 0.001f * 4.28f);
                if(Gimbal_Mode_Get() == TAKEHEAD_MODE)  // 遥控控制下底盘不能移动，通道分配给了取头机构
                {
                    if(Remote_Pack.rc.std_ch3 > 0.5f)
                        Track_Target_Speed = TRACK_SPEED_DEFAULT;
                    else if(Remote_Pack.rc.std_ch3 < -0.5f)
                        Track_Target_Speed = -TRACK_SPEED_DEFAULT;
                    else
                        Track_Target_Speed = 0;

                    if(Remote_Pack.rc.std_ch2 > 0.5f)
                        Clamp_Target_Speed = CLAMP_SPEED_DEFAULT;
                    else if(Remote_Pack.rc.std_ch2 < -0.5f)
                        Clamp_Target_Speed = -CLAMP_SPEED_DEFAULT;
                    else
                        Clamp_Target_Speed = 0;
                }
                break;
            default: break;
        }
    }
}
/* ------------------------------------- 电机目标值处理 ----------------------------------------------*/

/* ------------------------------------- 外部调用接口 ----------------------------------------------*/
void Motor_Config_Init(void)
{
    Motor_PID_Init();
    Motor_Target_Init();
}

void Motor_Config_Update(void)
{
    Remote_Input_Scale_Update();   //先更新遥控输入衰减系数
    Motor_PID_Update();
    Motor_Target_Update();
}

/* 把经过限幅的最终目标角同步给PID使用的变量，需在Gimbal_Target_Angle_Limit之后调用 */
void Motor_Target_Output(void)
{
    switch(Gimbal_Mode_Get())
    {
        case INIT_MODE:
            Yaw_Target_Pos   = GIMBAL_YAW_MIDDLE_ANGLE;
            Pitch_Target_Pos = GIMBAL_PITCH_MIDDLE_ANGLE;
            break;
        case FOLLOW_MODE:
        case AUTO_AIM_ARMOR_MODE:
            Yaw_Target_Pos   = Gimbal_Target_Angle.follow_yaw;
            Pitch_Target_Pos = Gimbal_Target_Angle.follow_pitch;
            break;
        default:    //停止/分离/隧道模式用编码器系
            Yaw_Target_Pos   = Gimbal_Target_Angle.separation_yaw;
            Pitch_Target_Pos = Gimbal_Target_Angle.separation_pitch;
            break;
    }
}
/* ------------------------------------- 外部调用接口 ----------------------------------------------*/
