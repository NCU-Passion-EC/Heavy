#include "motor_control.h"
#include "DM4310.h"
#include "bsp_can.h"
#include "monitor.h"
#include "motor_config.h"
#include "mode_manager.h"
#include "pid.h"
#include "communication.h"
#include "APP_Tasks.h"

#define PI 3.14159265358979323846f
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))

Shoot_Heat_Data_t Shoot_Heat_Data;
Gimbal_Target_Angle_t Gimbal_Target_Angle;
Gimbal_Get_Angle_t    Gimbal_Get_Angle;
//因为yaw和pitch的get在不同模式下会变化，这里引入指针变量来进行处理
static float *pYaw_Get_Pos   = &Gimbal_Get_Angle.separation_yaw;           
static float *pYaw_Get_Vel   = &Gimbal_Get_Angle.separation_yaw_velocity;  
static float *pPitch_Get_Pos = &Gimbal_Get_Angle.separation_pitch;         
static float *pPitch_Get_Vel = &Gimbal_Get_Angle.separation_pitch_velocity;
static uint16_t single_fire_cnt;
bool Reverse_Flag;

/* --------------------------- 电机相关角度处理 -------------------------- */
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
/* yaw,pitch的Get值来源的选择，这部分要和Target同步，写在motor_config里了 */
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
	//编码器反馈还没收到时不要用0去同步目标，否则pitch会被限幅到下限
	if(Gimbal_Mode_Get()!=SEPARATION_MODE && Gimbal_Mode_Get()!=INIT_MODE && Yaw_Motor.Error!=0 && Pitch_Motor.Error!=0)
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
	Motor_Target_Output();
}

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
/* --------------------------- 电机相关角度处理 -------------------------- */

/* ------------------------------ 电机控制 ------------------------------ */
static void Motor_PID_Calc(void)
{
    //发射
	//第一级摩擦轮
    PID_Calc(L1Friction.ppid, Friction_Motor_L1_Get_Speed, *L1Friction.target);//左边摩擦轮速度
    PID_Calc(R1Friction.ppid, Friction_Motor_R1_Get_Speed, *R1Friction.target);//右边摩擦轮速度 
    PID_Calc(M1Friction.ppid, Friction_Motor_M1_Get_Speed, *M1Friction.target);//中间摩擦轮速度
	//第二级摩擦轮
    PID_Calc(L2Friction.ppid, Friction_Motor_L2_Get_Speed, *L2Friction.target);//左边摩擦轮速度
    PID_Calc(R2Friction.ppid, Friction_Motor_R2_Get_Speed, *R2Friction.target);//右边摩擦轮速度 
    PID_Calc(M2Friction.ppid, Friction_Motor_M2_Get_Speed, *M2Friction.target);//中间摩擦轮速度

    PID_Improve_Calc(Dial.ppid, Dial_Motor_Get_Pos, Dial_Motor_Get_Speed, *Dial.target);
    //云台
    PID_Improve_Calc(Yaw.ppid,   *pYaw_Get_Pos,   *pYaw_Get_Vel,   *Yaw.target);
    PID_Improve_Calc(Pitch.ppid, *pPitch_Get_Pos, *pPitch_Get_Vel, *Pitch.target);

	//取头
	PID_Calc(Track.ppid, Track_Motor_Get_Speed, *Track.target);
	PID_Calc(Clamp.ppid, Clamp_Motor_Get_Speed, *Clamp.target);
}
static void Motor_Enable(void)
{
	static uint16_t retry_cnt = 0;
	//故障或还没收到反馈时，每100ms重试一次清错+使能，避免每2ms发一次使能/清错干扰MIT控制帧
	if(retry_cnt > 0)
	{
		retry_cnt--;
		return;
	}
	retry_cnt = 50;

	if(Yaw_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, YAW_MOTOR_CANID);
		DM4310_Enable(&hcan2, YAW_MOTOR_CANID);
	}
	if(Pitch_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan1, PITCH_MOTOR_CANID);
		DM4310_Enable(&hcan1, PITCH_MOTOR_CANID);
	}
	if(Dial_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, DIAL_MOTOR_CANID);
		DM4310_Enable(&hcan2, DIAL_MOTOR_CANID);
	}
}

void Motor_Control(void)
{
	Motor_Enable();
	Gimbal_Data_Update();
	Shoot_Data_Update();
	Motor_PID_Calc();
	//调试阶段先给0力矩，防止首次上电云台乱动；确认方向/限位后再换成各轴PID输出
	Gimbal_Yaw_Torque_Control(Yaw.ppid->pos_out);		//Yaw.ppid->pos_out		can2
	Gimbal_Pitch_Torque_Control(Pitch.ppid->pos_out);	//Pitch.ppid->pos_out   can1
	Gimbal_Dial_Torque_Control(Dial.ppid->pos_out);		//Dial.ppid->pos_out    can2
	Gimbal_Friction_First_Current_Control(L1Friction.ppid->pos_out, R1Friction.ppid->pos_out, M1Friction.ppid->pos_out);   // can1
	Gimbal_Friction_Second_Current_Control(L2Friction.ppid->pos_out, R2Friction.ppid->pos_out, M2Friction.ppid->pos_out);   // can1
	TakeHead_Current_Control(Track.ppid->pos_out, Clamp.ppid->pos_out);	// can2

	Gimbal_MiniPC_Data_Send();	// uart6，函数内部有 1/4 分频，2ms 调用 → 约 125Hz
	Gimbal_Custom_Data_Send();	// can2
	Gimbal_Remote_Data_Send();	// can2，云台 -> 底盘/机械臂 遥控数据（0x110）
    Gimbal_UI_Data_Send(0, 0, 0, 0 , 0, 0);// 这部分后面调车的时候再来补
    Gimbal_Version_Data_Send();	// can2，内部 1/500 分频 → 1Hz，广播固件版本号 0x150

	// Gimbal_Yaw_Torque_Control(0);		//Yaw.ppid->pos_out		can2
	// Gimbal_Pitch_Torque_Control(0);		//Pitch.ppid->pos_out   can1
	// Gimbal_Dial_Torque_Control(0);		//Dial.ppid->pos_out    can2
	// Gimbal_Friction_First_Current_Control(0,0,0);    // can1
	// Gimbal_Friction_Second_Current_Control(0,0,0);   // can1
	// TakeHead_Current_Control(0, 0);	// can2
	
	BSP_CAN_Tx_Process();   //兜底：发送完成中断之外，再补一次本周期入队的帧
}
/* ------------------------------ 电机控制 ------------------------------ */
