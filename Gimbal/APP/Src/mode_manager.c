/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : 
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "mode_manager.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Switch_Var_t Switch_Var;
Gimbal_Control_Mode_enum Control_Mode;

/* 内部变量 ------------------------------------------------------------------*/
//云台当前模式，上一次的云台模式,上上一次的云台模式（除了一开始二者都是STOP_MODE外，其他时候二者一定不同）,修改和获取云台模式都通过函数来间接实现，这样可以防止自己有时候犯蠢直接修改变量而导致上一次的云台模式获取出错
static Gimbal_Mode_enum Gimbal_Mode, Gimbal_Mode_Last, Gimbal_Mode_LLast;
static Shoot_Mode_enum Shoot_Mode, Shoot_Mode_Last;//修改和获取模式时要使用函数而不是直接修改或者读变量
 
/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/* 获取当前云台模式，外部接口 */
Gimbal_Mode_enum Gimbal_Mode_Get(void)
{
    return Gimbal_Mode;
}
/* 获取当前发射模式，外部接口 */
Shoot_Mode_enum Shoot_Mode_Get(void)
{ 
    return Shoot_Mode;
}

/* 清除云台各模式标志位 */
void Gimbal_Mode_FLAG_Clear(void)
{
	
}
/* 清除发射模式标志位 */
void Shoot_Mode_Change_Clear(void)
{
	// Single_Fire_Cnt=0;
	// Reverse_Cnt=0;
}

/**
  * @brief		 改变云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		   none
  * @attention   选择云台模式时不能直接令 Gimbal_Mode = ***;
                 而是要通过本函数来选择，因为不同模式之间存在着不同的联系关系，并且需要记录切换成当前模式前的上一个模式
*/
void Gimbal_Mode_Change(uint8_t Mode)
{
//	if(Gimbal_Mode==INIT_MODE && Gimbal_Mode==STOP_MODE)//初始化模式时不允许修改模式
//		return;
	if(Gimbal_Mode != Mode)//若当前云台模式变化了则记录变化前一刻的模式
	{
		Gimbal_Mode_Last = Gimbal_Mode;  //给云台上一次模式赋值
		Gimbal_Mode_LLast = Gimbal_Mode_Last;
		
		Gimbal_Mode_FLAG_Clear();        //清除云台标志位
	}
	Gimbal_Mode = Mode;
}

// /**
//   * @brief		停止模式设置
//   * @param[out]	none
//   * @param[in]	none
//   * @retval		none
//   * @attention  none             
// */
// static void Gimbal_StopMode_Set(void)
// {
// 	//开关
// 	Move_Motor_Switch(0,0);
// 	Shoot_Motor_Switch(0,0);
// 	//逻辑
// //	if(Gimbal_Mode_Last == STOP_MODE)//只有在程序一开始运行时Gimbal_Mode_Last和Gimbal_Mode_才会同时为STOP_MODE
// //	{
// //		Gimbal_Mode_Change(INIT_MODE);
// //	}
// }

// /**
//   * @brief		初始化模式设置
//   * @param[out]	none
//   * @param[in]	none
//   * @retval		none
//   * @attention  none             
// */
// static void Gimbal_InitMode_Set(void)
// {
// 	//用于超时退出的计数
// 	static uint32_t Init_Cnt=0;
// 	Init_Cnt++;
// 	//如果电机没有回应，即电机没上电或无法通信则一直不进行初始化并超时计数清零
// 	if(!Detection_Flag.Motor_Answer)
// 	{
// 		Init_Cnt=0;
// 		return;
// 	}
// 	//开关
// 	Move_Motor_Switch(1,1);
// 	Shoot_Motor_Switch(0,0);
// 	//逻辑
// 	if((Init_Cnt > 2500) || Detection_Flag.Gimbal_Init)//若计数值超过5000或到达初始化位置则直接强制切换到到分离模式，防止一直卡死在初始化
// 	{
// 		//Gimbal_Mode_Change(STOP_MODE);
// 		if(Gimbal_Mode_Last_Get()==FOLLOW_MODE)
// 			Gimbal_Mode_Change(FOLLOW_MODE);
// 		else
// 		    Gimbal_Mode_Change(SEPARATION_MODE);
// 		return;
// 	}
	
// 	//指向正前面
// 	Gimbal_Target_Angle.separation_pitch=GIMBAL_PITCH_MIDDLE_ANGLE;
// 	Gimbal_Target_Angle.separation_yaw  =GIMBAL_YAW_MIDDLE_ANGLE;
// 	//切换PID控制结构体
// 	pGimbal_Yaw_PID = &Gimbal_InitMode_Yaw_PID;
// 	pGimbal_Pitch_PID = &Gimbal_InitMode_Pitch_PID;
// 	//目标yaw,pitch为分离的
// 	pGimbal_Yaw_Target_Angle = &Gimbal_Target_Angle.separation_yaw;
// 	pGimbal_Pitch_Target_Angle = &Gimbal_Target_Angle.separation_pitch;
// 	//获取yaw,pitch为分离的
// 	pGimbal_Yaw_Get_Angle = &Gimbal_Get_Angle.separation_yaw;
// 	pGimbal_Pitch_Get_Angle= &Gimbal_Get_Angle.separation_pitch;
// 	//获取yaw,pitch角速度为分离的
// 	pGimbal_Yaw_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_yaw_velocity;
// 	pGimbal_Pitch_Get_Angle_Velocity = &Gimbal_Get_Angle.separation_pitch_velocity;
// }
