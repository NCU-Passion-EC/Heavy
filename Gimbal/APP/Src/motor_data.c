#include "motor_data.h"
#include "mode_manager.h"
#include "bsp_usart.h"
#include "communication.h"
#include "monitor.h"
#include "APP_Tasks.h"
#include <stddef.h>

#define PI 3.14159265358979323846f
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))

Shoot_Heat_Data_t Shoot_Heat_Data;
Gimbal_Target_Angle_t Gimbal_Target_Angle;
Gimbal_Get_Angle_t    Gimbal_Get_Angle;
//因为yaw和pitch的get在不同模式下会变化，这里引入指针变量来进行处理
float *pYaw_Get_Pos   = &Gimbal_Get_Angle.separation_yaw;           
float *pYaw_Get_Vel   = &Gimbal_Get_Angle.separation_yaw_velocity;  
float *pPitch_Get_Pos = &Gimbal_Get_Angle.separation_pitch;         
float *pPitch_Get_Vel = &Gimbal_Get_Angle.separation_pitch_velocity;
static uint16_t single_fire_cnt;
bool Reverse_Flag;

// 电机目标值设置变量
static float Dial_Target_Pos, Yaw_Target_Pos, Pitch_Target_Pos;
static float Friction_First_Target_Speed, Friction_Second_Target_Speed;
static float L1Friction_Target_Speed, R1Friction_Target_Speed, M1Friction_Target_Speed;
static float L2Friction_Target_Speed, R2Friction_Target_Speed, M2Friction_Target_Speed;
static float Track_Target_Speed, Clamp_Target_Speed;
static float Dial_Magazine_Pos[DIAL_CAPACITY+1];//拨盘弹槽位置
static float Dial_Magazine_Init_Pos;            //拨盘上电选择的初始位置
static uint8_t Dial_Init_Flag;                  //拨盘初始位置是否已经根据电机反馈计算过

/* ---------------------------------------------------------- 云台电机角度处理 ----------------------------------------------------------------- */
/* yaw，pitch目标角限幅 */
static void Gimbal_Target_Angle_Limit(void)
{	
	static float tmp1,tmp1last,tmp2,tmp2last,delta;
	//如果不是都等于0则进行yaw目标角度限位
	if(!(GIMBAL_YAW_LEFT_LIMIT_ANGLE==0 && GIMBAL_YAW_RIGHT_LIMIT_ANGLE==0))
	{		
		Gimbal_Target_Angle.separation_yaw = Limit_Range(Gimbal_Target_Angle.separation_yaw, GIMBAL_YAW_RIGHT_LIMIT_ANGLE,GIMBAL_YAW_LEFT_LIMIT_ANGLE);
		delta=Gimbal_Get_Angle.follow_yaw - Gimbal_Get_Angle.separation_yaw;    //求得IMU系和电机系的偏角，因为限幅是在电机系下限的，follow下用的IMU要转换为编码器
		tmp1last=tmp1;	
        if(Gimbal_Target_Angle.follow_yaw < GIMBAL_YAW_RIGHT_LIMIT_ANGLE + delta+0.05 || Gimbal_Target_Angle.follow_yaw > GIMBAL_YAW_LEFT_LIMIT_ANGLE + delta - 0.05)
		    tmp1=0.95f*tmp1last + 0.05f*delta;//在限制的角度边缘进行滤波，防止发生抖动
		else
			tmp1 = delta;	
		Gimbal_Target_Angle.follow_yaw  = Limit_Range(Gimbal_Target_Angle.follow_yaw ,GIMBAL_YAW_RIGHT_LIMIT_ANGLE+tmp1,GIMBAL_YAW_LEFT_LIMIT_ANGLE+tmp1);
	}
	//如果不是都等于0则进行pitch目标角度限位
	if(!(GIMBAL_PITCH_UP_LIMIT_ANGLE==0 && GIMBAL_PITCH_DOWN_LIMIT_ANGLE==0))
	{
		Gimbal_Target_Angle.separation_pitch = Limit_Range(Gimbal_Target_Angle.separation_pitch,GIMBAL_PITCH_UP_LIMIT_ANGLE,GIMBAL_PITCH_DOWN_LIMIT_ANGLE);
		delta = Gimbal_Get_Angle.follow_pitch - Gimbal_Get_Angle.separation_pitch;
		tmp2last=tmp2;
		if(Gimbal_Target_Angle.follow_pitch < GIMBAL_PITCH_UP_LIMIT_ANGLE + delta+0.05 || Gimbal_Target_Angle.follow_pitch > GIMBAL_PITCH_DOWN_LIMIT_ANGLE + delta - 0.05)
		    tmp2=0.95f*tmp2last + 0.05f*delta;//在限制的角度边缘进行滤波，防止发生抖动
		else
			tmp2 = delta;	
		Gimbal_Target_Angle.follow_pitch  = Limit_Range(Gimbal_Target_Angle.follow_pitch ,GIMBAL_PITCH_UP_LIMIT_ANGLE+tmp2,GIMBAL_PITCH_DOWN_LIMIT_ANGLE+tmp2);
	}
}
static void Gimbal_Get_Angle_Select(void)
{
    //因为摩擦轮和拨盘的get来源都唯一，所以直接用电机反馈，不作中转，而yaw和pitch的来源有模式之分，所以要进行选择
    switch(Gimbal_Mode_Get())   // 根据不同模式，来将目标值来源切为IMU或编码器
    {
        case SEPARATION_MODE:
        case INIT_MODE:
            pYaw_Get_Pos   = &Gimbal_Get_Angle.separation_yaw;
            pYaw_Get_Vel   = &Gimbal_Get_Angle.separation_yaw_velocity;
            pPitch_Get_Pos = &Gimbal_Get_Angle.separation_pitch;
            pPitch_Get_Vel = &Gimbal_Get_Angle.separation_pitch_velocity;
            break;
        case FOLLOW_MODE:
        case AUTO_AIM_ARMOR_MODE:
            pYaw_Get_Pos   = &Gimbal_Get_Angle.follow_yaw;
            pYaw_Get_Vel   = &Gimbal_Get_Angle.follow_yaw_velocity;
            pPitch_Get_Pos = &Gimbal_Get_Angle.follow_pitch;
            pPitch_Get_Vel = &Gimbal_Get_Angle.follow_pitch_velocity;
            break;
        default: 
            pYaw_Get_Pos   = &Gimbal_Get_Angle.separation_yaw;
            pYaw_Get_Vel   = &Gimbal_Get_Angle.separation_yaw_velocity;
            pPitch_Get_Pos = &Gimbal_Get_Angle.separation_pitch;
            pPitch_Get_Vel = &Gimbal_Get_Angle.separation_pitch_velocity;
            break;
    }
}
/* 把经过限幅的最终目标角同步给PID使用的变量，需在Gimbal_Target_Angle_Limit之后调用 */
static void Gimbal_Target_Output(void)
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
/* yaw,pitch数据更新 */
static void Gimbal_Data_Update(void)
{
    Gimbal_Get_Angle_Select();  //用于选择是用follow还是separation
	//yaw,pitch角度，follow用imu，分离用编码器
	Gimbal_Get_Angle.follow_yaw   = Gimbal_IMU_Yaw;
	Gimbal_Get_Angle.follow_pitch = Gimbal_IMU_Pitch;
	Gimbal_Get_Angle.separation_yaw = Gimbal_Encoder_Yaw;
	Gimbal_Get_Angle.separation_pitch = Gimbal_Encoder_Pitch;
	
	//yaw,pitch角速度，，follow用imu，分离用编码器
	Gimbal_Get_Angle.follow_yaw_velocity = Gimbal_IMU_Yaw_Velocity;
	Gimbal_Get_Angle.follow_pitch_velocity = Gimbal_IMU_Pitch_Velocity;
	Gimbal_Get_Angle.separation_yaw_velocity = Gimbal_IMU_Yaw_Velocity;    //由于编码器传回的速度经常精度比IMU测的低，所以这里还是用IMU测的
	Gimbal_Get_Angle.separation_pitch_velocity = Gimbal_IMU_Pitch_Velocity;//由于编码器传回的速度经常精度比IMU测的低，所以这里还是用IMU测的
	
	if(Gimbal_Mode_Get()!=FOLLOW_MODE && Gimbal_Mode_Get()!=AUTO_AIM_ARMOR_MODE)
	{   //这里让不处于的模式下的Get和Target相等，可以防止模式切换时可能出现的角度跳变而引发的事故
	 	Gimbal_Target_Angle.follow_yaw   = Gimbal_Get_Angle.follow_yaw; 
        Gimbal_Target_Angle.follow_pitch = Gimbal_Get_Angle.follow_pitch;
	}
	//编码器反馈无效（未收到或故障）时不要用0去同步目标，否则pitch会被限幅到下限
	if(Gimbal_Mode_Get()!=SEPARATION_MODE && Gimbal_Mode_Get()!=INIT_MODE && Yaw_Motor.Error==1 && Pitch_Motor.Error==1)
	{   //这里让不处于的模式下的Get和Target相等，可以防止模式切换时可能出现的角度跳变而引发的事故
	 	Gimbal_Target_Angle.separation_yaw   = Gimbal_Get_Angle.separation_yaw;
        Gimbal_Target_Angle.separation_pitch = Gimbal_Get_Angle.separation_pitch;
	}
	//自瞄角度
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)
	{
		if(minipc_rx.state_flag==1)//自瞄如果有识别到
		{
			//由于视觉发过来的yaw角度范围是-PI到PI，而自己跟的的目标yaw角度范围是-∞到∞，直接令目标角度等于视觉角度会转圈直到跟的yaw角度范围转到-PI到PI，视觉那边不处理这个问题，那就电控这边处理这个问题
			//把视觉发过来的yaw角度与上一次yaw的目标角度的差值diff限制到-PI到PI
			float diff = minipc_rx.yaw_vision_angle - Gimbal_Target_Angle.follow_yaw;
            while (diff > PI)  diff -= 2*PI;
            while (diff < -PI) diff += 2*PI;
			Gimbal_Target_Angle.follow_yaw   += diff;
	        Gimbal_Target_Angle.follow_pitch =  minipc_rx.pitch_vision_angle;
		}
	}	
	//目标角度限制
	Gimbal_Target_Angle_Limit();
	//限幅后的最终目标同步给PID使用的变量
	Gimbal_Target_Output();
}
/* ---------------------------------------------------------- 云台电机角度处理 ----------------------------------------------------------------- */

/* ---------------------------------------------------------- 发射电机处理 ----------------------------------------------------------------- */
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
static void Shoot_Data_Update(void)
{
	Switch_Var.Dial_MiniPC = minipc_rx.fire_status;	// 这个应该写到自瞄处理的地方，先放这，记得改
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)
		Switch_Var.Dial = Switch_Var.Dial_MiniPC && Switch_Var.Dial_Remote;
	else
	 	Switch_Var.Dial = Switch_Var.Dial_Remote;
	if(Switch_Var.Dial == ON)
	{
		Switch_Var.Friction = ON; //若忘开摩擦轮，则先启动摩擦轮
		if(Detection_Flag.Friction_Speed)	// 检测摩擦轮基本达到目标转速后拨盘再动
			Switch_Var.Dial = ON;
		else
		 	Switch_Var.Dial = OFF;
	}
	switch (Shoot_Mode_Get())
	{
		case STOP_FIRE_MODE:
			//停止开火时保持弹丸计数不变，拨盘目标不会变化
			break;
		case SINGLE_FIRE_MODE:
			if(single_fire_cnt>0)
				single_fire_cnt--;
			if(Switch_Var.Dial==ON && single_fire_cnt==0)
			{
				Shoot_Heat_Data.bullet_num++;//射出弹丸计数加一
				Switch_Var.Dial = OFF;//拨盘标志位再清零
				Switch_Var.Dial_Remote = OFF;//单发请求已经消费，松开扳机再按才会再打一发
				single_fire_cnt = DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME/CONTROL_TASK_PERIOD;	//单发最小间隔，按控制任务周期换算
			}
			break;
		case REVERSE_MODE:
			if(!Reverse_Flag)
			{
				Reverse_Flag = 1;
				Shoot_Heat_Data.bullet_num-=2;
			}
			break;
		default: break;
	}
}
/* ---------------------------------------------------------- 发射电机处理 ----------------------------------------------------------------- */

/* ------------------------------------- 电机目标值更新 ------------------------------------------*/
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
    // Friction_First_Target_Speed  = FRICTION_FIRST_SPEED_DEFAULT;     // 双级摩擦轮不好像之前那样调速，要测冷热两种甚至多种工况的转速再切换
    L1Friction_Target_Speed = -Friction_First_Target_Speed * Switch_Var.Friction;
    R1Friction_Target_Speed =  Friction_First_Target_Speed * Switch_Var.Friction;
    M1Friction_Target_Speed =  Friction_First_Target_Speed * Switch_Var.Friction;

    // Friction_Second_Target_Speed = FRICTION_SECOND_SPEED_DEFAULT;    // 这里也先注释，后续调试后再改
    L2Friction_Target_Speed = -Friction_Second_Target_Speed * Switch_Var.Friction;
    R2Friction_Target_Speed =  Friction_Second_Target_Speed * Switch_Var.Friction;
    M2Friction_Target_Speed =  Friction_Second_Target_Speed * Switch_Var.Friction;

    //拨盘上电时电机可能还没有反馈，等收到第一帧正常反馈后再确定初始槽位，避免按0角度选槽
    if(Dial_Init_Flag == 0 && Dial_Motor.Error == 1)
    {
        Dial_Magazine_Init_Pos_Get();
        Dial_Init_Flag = 1;
    }
    //拨盘目标是绝对位置：初始槽位 + 已打弹数*单发角度
    Dial_Target_Pos        = Dial_Magazine_Init_Pos + Shoot_Heat_Data.bullet_num * DIAL_SINGLE_SHOOT_ADD_POS;
    //云台：手动增量直接累加到目标角上，限幅和最终目标的选择在Gimbal_Data_Update里完成
    if((!(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE && minipc_rx.state_flag==1)) && Gimbal_Mode_Get() != STOP_MODE)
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
                    Track_Target_Speed = TRACK_SPEED_DEFAULT * Switch_Var.Track;
                    else if(Remote_Pack.key.press_s)
                        Track_Target_Speed = -TRACK_SPEED_DEFAULT * Switch_Var.Track;
                    else Track_Target_Speed = 0;

                    if(Remote_Pack.key.press_q)
                        Clamp_Target_Speed = CLAMP_SPEED_DEFAULT * Switch_Var.Clamp;
                    else if(Remote_Pack.key.press_e)
                        Clamp_Target_Speed = -CLAMP_SPEED_DEFAULT * Switch_Var.Clamp;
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
                        Track_Target_Speed = TRACK_SPEED_DEFAULT * Switch_Var.Track;
                    else if(Remote_Pack.rc.std_ch3 < -0.5f)
                        Track_Target_Speed = -TRACK_SPEED_DEFAULT * Switch_Var.Track;
                    else
                        Track_Target_Speed = 0;

                    if(Remote_Pack.rc.std_ch2 > 0.5f)
                        Clamp_Target_Speed = CLAMP_SPEED_DEFAULT * Switch_Var.Clamp;
                    else if(Remote_Pack.rc.std_ch2 < -0.5f)
                        Clamp_Target_Speed = -CLAMP_SPEED_DEFAULT * Switch_Var.Clamp;
                    else
                        Clamp_Target_Speed = 0;
                }
                break;
            default: break;
        }
    }
}
/* ------------------------------------- 电机目标值更新 ------------------------------------------*/

/* ------------------------------------- 外部调用函数 ------------------------------------------*/
void Motor_Target_Init(void)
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

void Motor_Data_Update(void)
{
    Motor_Target_Update();
    Gimbal_Data_Update();
    Shoot_Data_Update();
}
