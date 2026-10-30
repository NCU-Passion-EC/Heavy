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
#include "BMI088driver.h"
#include "bsp_usart.h"
#include "monitor.h"
#include "motor_control.h"
#include "remote_data.h"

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
/* ------------------------------- 模式切换接口 ------------------------------------ */
/* 清除云台各模式标志位 */
static void Gimbal_Mode_FLAG_Clear(void)
{
	
}
/* 清除发射模式标志位 */
static void Shoot_Mode_Change_Clear(void)
{

}
/**
  * @brief		 改变云台模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		   none
  * @attention   选择云台模式时不能直接令 Gimbal_Mode = ***;
                 而是要通过本函数来选择，因为不同模式之间存在着不同的联系关系，并且需要记录切换成当前模式前的上一个模式
*/
static void Gimbal_Mode_Change(Gimbal_Mode_enum Mode)
{
	if(Gimbal_Mode != Mode)//若当前云台模式变化了则记录变化前一刻的模式
	{
		Gimbal_Mode_Last = Gimbal_Mode;  //给云台上一次模式赋值
		Gimbal_Mode_LLast = Gimbal_Mode_Last;
		Gimbal_Mode_FLAG_Clear();        //清除云台标志位
	}
	Gimbal_Mode = Mode;
}
/**
  * @brief		 改变射击模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   选择射击模式时不能直接令 Shoot_Mode = ***;
                 而是要通过本函数来选择，因为不同模式之间存在着不同的联系关系，并且需要记录切换成当前模式前的上一个模式
				 当射击模式真的切换时会顺带清除射击相关的标志位
*/
static void Shoot_Mode_Change(Shoot_Mode_enum Mode)
{
	if(Shoot_Mode_Get() == REVERSE_MODE )//如果当前正处于反转模式且要切换的模式不是停止模式则直接返回，不让切换模式
		return;
	if(Shoot_Mode != Mode)//若当前云台模式变化了则记录变化前一刻的模式
	{
		Shoot_Mode_Last = Shoot_Mode;  //给云台上一次模式赋值
		Shoot_Mode_Change_Clear();     //清除射击相关的标志位
	}
	Shoot_Mode = Mode;
}	
/* -------------------------------模式切换接口 ------------------------------------ */

/* ------------------------------- 各模式设置 ------------------------------------ */
//电机开关
static void Motor_Switch(bool friction_motor_switch, bool dial_motor_switch, bool yaw_motor_switch, bool pitch_motor_switch)
{
    Switch_Var.Friction_Motor = friction_motor_switch;
    Switch_Var.Dial_Motor     = dial_motor_switch;
    Switch_Var.Yaw_Motor      = yaw_motor_switch;
    Switch_Var.Pitch_Motor    = pitch_motor_switch;
}
//初始化模式设置
static void Gimbal_InitMode_Set(void)
{
    Motor_Switch(OFF, OFF, ON, ON);

    static uint32_t Init_Cnt = 0;
    Init_Cnt++;
    if(0)   //这里做电机上电检测
    {
        Init_Cnt = 0;
        return;
    }
    if((Init_Cnt > 2500) || Detection_Flag.Gimbal_Init)  //初始化完成检测或超时直接退出
        Gimbal_Mode_Change(SEPARATION_MODE);
}

//停止发射模式设置
static void Shoot_StopFire_Set(void)
{
    Switch_Var.Friction    = OFF;
    Switch_Var.Dial        = OFF;
    Switch_Var.Dial_Remote = OFF;
    Switch_Var.Dial_MiniPC = OFF;
}
//单发模式设置
static void Shoot_SingleFire_Set(void)
{
    static uint8_t trigger_button_last = 0;
    Switch_Var.Friction = ON;
    if(Remote_Pack.rc.trigger_button==1 && trigger_button_last==0)	// 按一次扳机开一次火
		Switch_Var.Dial_Remote = ON;
	trigger_button_last = Remote_Pack.rc.trigger_button;
}
//堵转后的反转模式设置
static void Shoot_Reverse_Set(void)
{
    if(Reverse_Flag == 1 && (Dial_Motor_Get_Pos - *Dial.target) < DIAL_SINGLE_SHOOT_ADD_POS)
    {
        Reverse_Flag = 0;
        Detection_Flag.Dial_Stall = 0;
        Shoot_Mode_Change(Shoot_Mode_Last);
    }
}
static void Mode_Set(void)
{
    switch(Gimbal_Mode) // 除了初始化模式要做检测，其他都只是做电机的开关
    {
        case STOP_MODE:
            Motor_Switch(OFF, OFF, OFF, OFF);
            break;
        case INIT_MODE:
            Gimbal_InitMode_Set();
            break;
        case SEPARATION_MODE:
        case FOLLOW_MODE:
        case AUTO_AIM_ARMOR_MODE:
            Motor_Switch(ON, ON, ON, ON);
            break;
        default: break;
    }

    if(Detection_Flag.Dial_Stall == 1)  Shoot_Mode_Change(REVERSE_MODE);
    switch(Shoot_Mode)
    {
        case STOP_FIRE_MODE:
            Shoot_StopFire_Set();
            break;
        case SINGLE_FIRE_MODE:
            Shoot_SingleFire_Set();
            break;
        case REVERSE_MODE:
            Shoot_Reverse_Set();
            break;
        default: break;
    }
}
/* ------------------------------- 各模式设置 ------------------------------------ */

/* ------------------------------- 云台控制模式 --------------------------------- */
static void Remote_Control_Set(void)
{
    if(Shoot_Mode != STOP_FIRE_MODE)    // 遥控控制模式下禁用发射
        Shoot_Mode_Change(STOP_FIRE_MODE);
    switch(Remote_Pack.rc.mode_selection)
    {
        case LEFT_BUTTON_PRESS:
        case PAUSE_BUTTON_PRESS:
            Gimbal_Mode_Change(STOP_MODE);  // 全局停止，所有电机失力
        case RIGHT_BUTTON_PRESS:
            Gimbal_Mode_Change(SEPARATION_MODE);    //切分离模式
            break;
        case TRIGGER_BUTTON_PRESS:
            Gimbal_Mode_Change(FOLLOW_MODE);        //切跟随模式
            break;
        default: break;
    }
}
static void Shoot_Contorl_Set(void)
{
    switch(Remote_Pack.rc.mode_selection)
    {
        case LEFT_BUTTON_PRESS: // 切分离，关发射
            Gimbal_Mode_Change(SEPARATION_MODE);
            Shoot_Mode_Change(STOP_FIRE_MODE);
            break;
        case PAUSE_BUTTON_PRESS:    // 全局停止，所有电机失力
            Gimbal_Mode_Change(STOP_MODE);
            Shoot_Mode_Change(STOP_FIRE_MODE);
            break;
        case RIGHT_BUTTON_PRESS:    // 进自瞄
            Gimbal_Mode_Change(AUTO_AIM_ARMOR_MODE);
            Shoot_Mode_Change(SINGLE_FIRE_MODE);
            break;
        case TRIGGER_BUTTON_PRESS:  // 动扳机只影响拨盘
            Shoot_Mode_Change(SINGLE_FIRE_MODE);
            break;
        default: break;
    }
}
static void MouseKey_Control_Set(void)
{
    if(Remote_Pack.mouse.new_press_f)
        Gimbal_Mode_Change(FOLLOW_MODE);
    if(Remote_Pack.mouse.new_press_r)
        Gimbal_Mode_Change(SEPARATION_MODE);
    if(Remote_Pack.mouse.new_press_b)
    {
        Gimbal_Mode_Change(STOP_MODE);
        Shoot_Mode_Change(STOP_FIRE_MODE);
    }
    if(Remote_Pack.mouse.new_press_z)
        Shoot_Mode_Change(SINGLE_FIRE_MODE);
    if(Remote_Pack.mouse.new_press_ctrl && Remote_Pack.mouse.new_press_z)
        Shoot_Mode_Change(STOP_FIRE_MODE);
    if(Remote_Pack.mouse.press_r)
        Gimbal_Mode_Change(AUTO_AIM_ARMOR_MODE);
    else
        Gimbal_Mode_Change(Gimbal_Mode_Last);
    if(Remote_Pack.mouse.press_l)
    {
        Switch_Var.Friction    = ON;
        Switch_Var.Dial_Remote = ON;
    }
    else Switch_Var.Dial_Remote = OFF;
}
static void Control_Mode_Select(void)
{
    // 下面新旧遥控器的都写了，不用的就注释掉
    switch(Remote_Pack.rc.switch_toggle)
    {
        case ST_LEFT:
            Control_Mode = REMOTE_CONTROL;
            Remote_Control_Set();
            break;
        case ST_MID:
            Control_Mode = SHOOT_CONTROL;
            Shoot_Contorl_Set();
            break;
        case ST_RIGHT:
            Control_Mode = MOUSEKEY_CONTROL;
            MouseKey_Control_Set();
            break;
        default: break;
    }
    // switch(Remote_Pack.rc.s1)
    // {
    //     case SW_DOWN:
    //         Remote_Control_Set();
    //         break;
    //     case SW_MID:
    //         Shoot_Contorl_Set();
    //         break;
    //     case SW_UP:
    //         MouseKey_Control_Set();
    //         break;
    //     default: break;
    // }
}
/* ------------------------------- 云台控制模式 --------------------------------- */

/* ------------------------------- 外部调用接口 --------------------------------- */
void Mode_Manager(void)
{
    Control_Mode_Select();
    Mode_Set();
}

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
/* ------------------------------- 外部调用接口 --------------------------------- */
