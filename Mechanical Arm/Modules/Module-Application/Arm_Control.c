#include "Arm_Control.h"

#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
#define PosChange_Increment(x,target)	((x) < (target) ? (POS_GROWTH_FACTOR) : (-POS_GROWTH_FACTOR))

// 六个轴、一个夹爪电机PID结构体
pid_t Yaw_PID, Pitch1_PID, Pitch2_PID, Pitch3_PID, Roll1_PID, Roll2_PID, Clamp_PID;	

// 电机的目标参数，不放数组里更直观
float Yaw_POSET, Pitch1_POSET, Pitch2_POSET, Pitch3_POSET, Roll1_POSET, Roll2_POSET, Clamp_POSET;

Motor_State_Enum Motor_State; 	// 电机使能状态
Switch_t Switch;				// 电机开关
RC_Pos_Delta_t RC_Pos_Delta;	// 遥控模式下电机目标位置的变化值

/*-------------------------------- PID相关 -------------------------------------*/
/* 机械臂的七个电机PID初始化 */
void Arm_Motor_PID_Init(void)
{
	// 达妙电机限幅先都只给10，后续调的时候再调整
	//				        pid结构体  max_out  max_iout   Kf    Kp    Ki    Kd 
	PID_Improve_Param_Init(&Yaw_PID,    10.0f,    2.0f,    0.0f, 0.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Pitch1_PID, 10.0f,    2.0f,    0.0f, 0.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Pitch2_PID, 10.0f,    2.0f,    0.0f, 0.0f, 0.0f, 0.0f);
	
	//4310
	PID_Improve_Param_Init(&Pitch3_PID, 10.0f,    2.0f,    0.0f, 0.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Roll1_PID,  10.0f,    2.0f,    0.0f, 0.0f, 0.0f, 0.0f);
	
	//2006
	PID_Improve_Param_Init(&Roll2_PID,  1.00f,    0.5f,    0.0f, 0.0f, 0.0f, 0.0f);
	PID_Improve_Param_Init(&Clamp_PID,  1.00f,    0.5f,    0.0f, 0.0f, 0.0f, 0.0f);
}

/* 机械臂的七个电机PID计算 */
void Arm_Motor_PID_Calc(void)
{
	PID_Improve_Calc(&Yaw_PID, 	  Yaw_Motor.Pos_Total, 	  Yaw_Motor.Vel, 	Yaw_POSET);
	PID_Improve_Calc(&Pitch1_PID, Pitch1_Motor.Pos_Total, Pitch1_Motor.Vel, Pitch1_POSET);
	PID_Improve_Calc(&Pitch2_PID, Pitch2_Motor.Pos_Total, Pitch2_Motor.Vel, Pitch2_POSET);
	
	PID_Improve_Calc(&Pitch3_PID, Pitch3_Motor.Pos_Total, Pitch3_Motor.Vel, Pitch3_POSET);
	PID_Improve_Calc(&Roll1_PID,  Roll1_Motor.Pos_Total,  Roll1_Motor.Vel,  Roll1_POSET);
	
	PID_Improve_Calc(&Roll2_PID,  Roll2_Motor.output_total_angle_rad, Roll2_Motor.speed_rad, Roll2_POSET);
	PID_Improve_Calc(&Clamp_PID,  Clamp_Motor.output_total_angle_rad, Clamp_Motor.speed_rad, Clamp_POSET);
}
/*-------------------------------- PID相关 -------------------------------------*/


/*------------------------------- 电机控制 -------------------------------------*/
/* 达妙电机使能并检测电机是否使能 */
void Arm_Motor_Enable(void)
{
	// CAN1发送
	if(Yaw_Motor.Error != 1)
	{
		DM4340_ClearError(&hcan1, YAW_MOTOR_CANID);
		DM4340_Enable(&hcan1, YAW_MOTOR_CANID);
	}
	if(Pitch1_Motor.Error != 1)
	{
		DM8009_ClearError(&hcan1, PITCH1_MOTOR_CANID);
		DM8009_Enable(&hcan1, PITCH1_MOTOR_CANID);
	}
	if(Pitch2_Motor.Error != 1)
	{
		DM4340_ClearError(&hcan1, PITCH2_MOTOR_CANID);
		DM4340_Enable(&hcan1, PITCH2_MOTOR_CANID);
	}
	
	// CAN2发送
	if(Pitch3_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, PITCH3_MOTOR_CANID);
		DM4310_Enable(&hcan2, PITCH3_MOTOR_CANID);
	}
	if(Roll1_Motor.Error != 1)
	{
		DM4310_ClearError(&hcan2, ROLL1_MOTOR_CANID);
		DM4310_Enable(&hcan2, ROLL1_MOTOR_CANID);
	}
	
	if(Yaw_Motor.Error == 1 && Pitch1_Motor.Error == 1 && Pitch2_Motor.Error == 1 \
		&& Pitch3_Motor.Error == 1 && Roll1_Motor.Error == 1)
			Motor_State = Ready;
	else	Motor_State = Fault;
}

/* 达妙电机设置零点 */
void Arm_Motor_Zero_PosSet(void)
{
	DM4340_SetZeroPosition(&hcan1, YAW_MOTOR_CANID);
	DM8009_SetZeroPosition(&hcan1, PITCH1_MOTOR_CANID);
	DM4340_SetZeroPosition(&hcan1, PITCH2_MOTOR_CANID);
	
	DM4310_SetZeroPosition(&hcan2, PITCH3_MOTOR_CANID);
	DM4310_SetZeroPosition(&hcan2, ROLL1_MOTOR_CANID);
}

/* 机械臂的七个电机控制 */
void Arm_Motor_Control(void)
{
	Arm_Motor_PID_Calc();
	// CAN1发送
	Yaw_Motor_Control(Yaw_PID.pos_out);
	Pitch1_Motor_Control(Pitch1_PID.pos_out);
	Pitch2_Motor_Control(Pitch2_PID.pos_out);
	
	// CAN2发送
	Pitch3_Motor_Control(Pitch3_PID.pos_out);
	Roll1_Motor_Control(Roll1_PID.pos_out);
	M2006_Motor_Control(Roll2_PID.pos_out, Clamp_PID.pos_out);
}
/*------------------------------- 电机控制 -------------------------------------*/


/*------------------------------ 目标值设置 -------------------------------------*/
/* 电机位置限幅*/
static void Arm_Motor_Pos_Limit(void)
{
	Yaw_POSET    = Limit_Range(Yaw_POSET,    -3.14f, 3.14f);	// yaw有过零处理，而且可能转整圈，应该不要限幅，但是为了安全起见先加上
	Pitch1_POSET = Limit_Range(Pitch1_POSET, -1.00f, 1.00f);
	Pitch2_POSET = Limit_Range(Pitch2_POSET, -1.00f, 1.00f);
	Pitch3_POSET = Limit_Range(Pitch3_POSET, -1.00f, 1.00f);
	Roll1_POSET	 = Limit_Range(Roll1_POSET,  -3.14f, 3.14f);
	Roll2_POSET	 = Limit_Range(Roll2_POSET,  -3.14f, 3.14f);
	Clamp_POSET	 = Limit_Range(Clamp_POSET,  -3.14f, 3.14f);
} 

/* 上电初始设置 */
void Arm_Init_POSET(void)
{
	Yaw_POSET	 = Yaw_Motor.Pos_Total;
	Pitch1_POSET = Pitch1_Motor.Pos_Total;
	Pitch2_POSET = Pitch2_Motor.Pos_Total;
	Pitch3_POSET = Pitch3_Motor.Pos_Total;
	Roll1_POSET	 = Roll1_Motor.Pos_Total;
	Roll2_POSET	 = Roll2_Motor.output_total_angle_rad;
	Clamp_POSET  = Clamp_Motor.output_total_angle_rad;
}

/* 自定义控制器模式下，目标位置的设置 */
void Custom_Mode_POSET(Custom_Pack_t *pack)
{
	// 目标位置采用增量式变化，防止目标角度突变带来的危险
	Yaw_POSET	 += PosChange_Increment(Yaw_POSET,pack->Yaw_Pos);
	Pitch1_POSET += PosChange_Increment(Pitch1_POSET,pack->Pitch1_Pos);
	Pitch2_POSET += PosChange_Increment(Pitch2_POSET,pack->Pitch2_Pos);
	Pitch3_POSET += PosChange_Increment(Pitch3_POSET,pack->Pitch3_Pos);
	Roll1_POSET	 += PosChange_Increment(Roll1_POSET,pack->Roll1_Pos);
	Roll2_POSET	 += PosChange_Increment(Roll2_POSET,pack->Roll2_Pos);
	Clamp_POSET  += PosChange_Increment(Clamp_POSET,pack->Clamp_Pos);
	
	Arm_Motor_Pos_Limit();
}

void Remote_Mode_POSET(RC_Pos_Delta_t *d)
{
	Yaw_POSET 		+= d->d_Yaw;
	Pitch1_POSET 	+= d->d_Pitch1;
	Pitch2_POSET	+= d->d_Pitch2;
	Pitch3_POSET	+= d->d_Pitch3;
	
	Arm_Motor_Pos_Limit();
}
/*------------------------------ 目标值设置 -------------------------------------*/
