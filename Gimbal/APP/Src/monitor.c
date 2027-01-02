#include "monitor.h"
#include "motor_config.h"
#include "motor_control.h"
#include "motor_data.h"
#include "mode_manager.h"
#include "APP_Tasks.h"
#include "communication.h"
#include <math.h>
#include <stdlib.h>
/* 内部宏定义 ----------------------------------------------------------------*/
/* 内部自定义数据类型的变量 --------------------------------------------------*/
Detection_Flag_t Detection_Flag;

/* 内部变量 ------------------------------------------------------------------*/
static uint32_t dial_stall_cnt;

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/* 堵转检测任务函数 */
static uint8_t Dial_Stall_Detect(void)
{
	//如果标志位已经置1了就不检测了，还认为是堵转，堵转标志位需要在反转执行后手动清0
	if(Detection_Flag.Dial_Stall==1)
		return 1;
	//检测是否堵转计数（每调用一次Monitor计一次数，阈值按监控任务周期换算）
	if(Shoot_Mode_Get() == SINGLE_FIRE_MODE && fabsf(Dial_Motor_Get_Speed) < 0.1f && Dial_Motor.Tor > 5.8f && dial_stall_cnt<DIAL_STALL_TIME/MONITOR_TASK_PERIOD)
		dial_stall_cnt++;
	else
		if(dial_stall_cnt>0) dial_stall_cnt--;
	//若计数大于一定值则清零计数并返回1
	if(dial_stall_cnt>=DIAL_STALL_TIME/MONITOR_TASK_PERIOD)
	{		
		dial_stall_cnt = 0;
		return 1;
	}
	else return  0;
}

void Monitor(void)
{
	//检测MiniPC是否回传消息
	Detection_Flag.MiniPC = (Minipc_Rx_Ok_Cnt != 0U) && ((HAL_GetTick() - Minipc_Rx_Time) < VISION_ONLINE_HOLD_MS);
    //检测拨盘是否堵转
    Detection_Flag.Dial_Stall = Dial_Stall_Detect();
    //检测摩擦轮转速是否接近预期：摩擦轮已开 + 六路都转起来 + PID误差接近0
	Detection_Flag.Friction_Speed =
		(Switch_Var.Friction == ON) &&
		(fabsf(L1Friction.ppid->err[0] + R1Friction.ppid->err[0] + M1Friction.ppid->err[0]) < 200) &&
		(fabsf((float)Friction_Motor_L1_Get_Speed) > 500.0f) &&
		(fabsf((float)Friction_Motor_M1_Get_Speed) > 500.0f) &&
		(fabsf((float)Friction_Motor_R1_Get_Speed) > 500.0f) &&
		(fabsf(L2Friction.ppid->err[0] + R2Friction.ppid->err[0] + M2Friction.ppid->err[0]) < 200) &&
		(fabsf((float)Friction_Motor_L2_Get_Speed) > 500.0f) &&
		(fabsf((float)Friction_Motor_M2_Get_Speed) > 500.0f) &&
		(fabsf((float)Friction_Motor_R2_Get_Speed) > 500.0f) ? 1 : 0;
    //云台是否到达初始化位置
    Detection_Flag.Gimbal_Init = ((fabs(Gimbal_Encoder_Yaw-GIMBAL_YAW_MIDDLE_ANGLE)<0.1f) && (fabs(Gimbal_Encoder_Pitch-GIMBAL_PITCH_MIDDLE_ANGLE)<0.1f)?1:0);
	//检测取头电机是否堵转
	Detection_Flag.Track_Stall = ((abs(Track_Motor_Get_Speed) < 100) && (fabs(Track_Motor.output_torque) > 0.5f)) ? 1 : 0;
	Detection_Flag.Clamp_Stall = ((abs(Clamp_Motor_Get_Speed) < 100) && (fabs(Clamp_Motor.output_torque) > 0.5f)) ? 1 : 0;
}

