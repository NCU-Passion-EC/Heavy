#include "Mode_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "IMU_Task.h"
#include "Joint_Control.h"
#include "Wheel_Control.h"
#include "arm_math.h"

Switch_Var_t Switch_Var;		// 电机开关，暂未启用
uint8_t Chassis_Slant_State;	// 底盘倾斜状态
uint8_t Chassis_Step_State;		// 底盘爬坡状态
uint8_t Move_Mode;				// 底盘运动模式			
uint8_t Move_Mode_Last;			// 底盘上一个运动模式
uint8_t Balance_Init_Flag;		// 平衡模式初始化标志位

void Chassis_Slant_Dectect_Schmitt(IMU_t *imu);		// 施密特触发的底盘倾斜状态检测
void Chassis_Step_Climb_Dectect(IMU_t *imu, DM4340P_Pack_t *joint_motor);	// 上台阶状态检测

void Mode_Task(void *argument)
{
    TickType_t previousWakeTime = xTaskGetTickCount();

    for(;;)
    {
		if (Joint_Motor_Enable_Dectect())
		{
			switch (Move_Mode)
			{
				case BALANCE_MODE:
					if(Move_Mode_Last != BALANCE_MODE)
					{
						Balance_Init_Flag = 0;
						Balance_Init_Flag = Balance_Pos_Init();
					}
					if (Balance_Init_Flag == 1)
					{
						Move_Mode_Last = BALANCE_MODE;
						Joint_Slant_Z_Calc(IMU.pitch, IMU.roll);
						Balance_Control_Calc();
					}
					break;
				
				case HAdjust_MODE:
					Hight_Adjust_Calc();
					break;
				
				case StepCLB_Mode:
					if(Move_Mode_Last != StepCLB_Mode)
					{
						Move_Mode_Last = StepCLB_Mode;
						Chassis_Step_State = READY;
					}
					Chassis_Step_Climb_Dectect(&IMU, Joint_Motor);
					Step_Climb_Calc(Chassis_Step_State, IMU.pitch);
					break;

				case TwistFB_MODE:	// 当平衡模式用
					Chassis_Slant_Dectect_Schmitt(&IMU);
					// if(Move_Mode_Last != TwistFB_MODE)
					// {
					// 	Move_Mode_Last = TwistFB_MODE;
					// 	TwistFB_Pos_Init();
					// }
					Twist_Control_Calc(Chassis_Slant_State);
					break;
				
				case TwistLR_MODE:	// 没有启用
					Chassis_Slant_Dectect_Schmitt(&IMU);
					if(Move_Mode_Last != TwistLR_MODE)
					{
						Move_Mode_Last = TwistLR_MODE;
						TwistLR_Pos_Init();
					}
					Twist_Control_Calc(Chassis_Slant_State);
					break;

				default:
					break;
			}
		}
		
        vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOD);
    }
}

/**
* @brief:      	改变底盘运动模式，并记录上一个模式
* @param[in]:   uint8_t Mode: 底盘模式
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Chassis_Mode_Change(uint8_t Mode)
{
	if (Move_Mode != Mode)
		Move_Mode_Last = Move_Mode;
	Move_Mode = Mode;
}

/**
* @brief:      	底盘倾斜状态检测，采用施密特触发，可以实现扭腰效果，
				但也可用于平衡，平衡效果不如去掉这个施密特触发
* @param[in]:   IMU_t *imu：IMU结构体，实际用到的也就pitch和roll
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Chassis_Slant_Dectect_Schmitt(IMU_t *imu)
{
   static int8_t   roll_state  = 0;
   static int8_t   pitch_state = 0;
   static uint32_t last_switch_time = 0;

   if (imu->roll > BALANCE_ENTER_TH)
       roll_state = +1;
   else if (imu->roll < -BALANCE_ENTER_TH)
       roll_state = -1;
   else
	{
       if (roll_state == +1 && imu->roll < BALANCE_EXIT_TH)
           roll_state = 0;
       else if (roll_state == -1 && imu->roll > -BALANCE_EXIT_TH)
           roll_state = 0;
   }

   if (imu->pitch > BALANCE_ENTER_TH)
       pitch_state = +1;
   else if (imu->pitch < -BALANCE_ENTER_TH)
       pitch_state = -1;
   else
	{
       if (pitch_state == +1 && imu->pitch < BALANCE_EXIT_TH)
           pitch_state = 0;
       else if (pitch_state == -1 && imu->pitch > -BALANCE_EXIT_TH)
           pitch_state = 0;
   }

   uint8_t new_state;
   if (roll_state == +1)
	{
       if (pitch_state == +1)      new_state = ((Roll_PSlant << 4) | Pitch_PSlant);
       else if (pitch_state == -1) new_state = ((Roll_PSlant << 4) | Pitch_NSlant);
       else                        new_state = Roll_PSlant;
   }
	else if (roll_state == -1) 
	{
       if (pitch_state == +1)      new_state = ((Roll_NSlant << 4) | Pitch_PSlant);
       else if (pitch_state == -1) new_state = ((Roll_NSlant << 4) | Pitch_NSlant);
       else                        new_state = Roll_NSlant;
   }
	else
	{
       if (pitch_state == +1)      new_state = Pitch_PSlant;
       else if (pitch_state == -1) new_state = Pitch_NSlant;
       else                        new_state = 0x00;
   }
	
	Chassis_Slant_State = new_state;
}

/**
* @brief:      	上台阶时的状态检测
* @param[in]:   IMU_t *imu：IMU结构体，实际用到的只有pitch
				DM4340P_Pack_t *joint_motor：关节电机结构体
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Chassis_Step_Climb_Dectect(IMU_t *imu, DM4340P_Pack_t *joint_motor)
{
	switch (Chassis_Step_State)
	{
		case READY:
			if (fabs(Joint_Motor[RR_JOINT_MOTOR].Pos) < 0.1 && fabs(Joint_Motor[LR_JOINT_MOTOR].Pos) < 0.1 &&	\
					fabs(joint_motor[RR_JOINT_MOTOR].Tor) > 2.0f && fabs(joint_motor[LR_JOINT_MOTOR].Tor) > 2.0f)
				Chassis_Step_State = START_CLIMBING;
			break;

		case START_CLIMBING:
			if (imu->pitch > 0.4)
				Chassis_Step_State = KEEP_CLIMBING;
			break;
		
		case KEEP_CLIMBING:
			if (imu->pitch <0.1)
				Chassis_Step_State = END_CLIMBING;
			break;
		
		case END_CLIMBING:
			if (fabs(Joint_Motor[RF_JOINT_MOTOR].Pos) < 0.1f && fabs(Joint_Motor[LF_JOINT_MOTOR].Pos) < 0.1f)
				Chassis_Step_State = READY;
			break;
		
		default:
			break;
	}
}
