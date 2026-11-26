#include "mode_manager.h"
#include "motor_control.h"
#include "bsp_usart.h"
#include "remote_data.h"
#include "communication.h"

Switch_Var_t Switch_Var;
Chassis_Control_Mode_enum Control_Mode;
static Chassis_Mode_enum Chassis_Mode, Chassis_Mode_Last;

static void Chassis_Mode_Change(Chassis_Mode_enum mode)
{
    if(Chassis_Mode != mode)
    {
        Chassis_Mode_Last = Chassis_Mode;
        Chassis_Mode = mode;
    }
    Chassis_Mode = mode;
}
static void Motor_Switch(bool wheel, bool rise)
{
    Switch_Var.Wheel = wheel;
	Switch_Var.Rise  = rise;
}

static void Mode_Set(void)
{
    switch(Chassis_Mode)
    {
        case STOP_MODE:
            Motor_Switch(OFF, OFF);
            break;
        case FOLLOW_MODE:
        case SEPARATION_MODE:
        case TAKEHEAD_MODE:
            Motor_Switch(ON, OFF);
            break;
        case RISE_MODE:
            Motor_Switch(ON, ON);
        default: break;
    }
}

/* ------------------------------- 底盘控制模式 --------------------------------- */
static void Remote_Control_Set(void)
{
    switch(Remote_Pack.rc.mode_selection)
    {
        case LEFT_BUTTON_PRESS:             // 云台和底盘保持一致，按这个键切停止模式
            Chassis_Mode_Change(STOP_MODE);  
            break;
        case RIGHT_BUTTON_PRESS:            // 云台按这个是切跟随模式，底盘在跟随模式下上台阶，所以给这个写成切为抬升模式
            Chassis_Mode_Change(RISE_MODE);
            break;
        case TRIGGER_BUTTON_PRESS:          // 云台和底盘保持一致，切跟随模式
            Chassis_Mode_Change(FOLLOW_MODE);
            break;
        case PAUSE_BUTTON_PRESS:            // 云台和底盘保持一致，切取头模式，这个模式下底盘只能在键鼠下左右平移，遥控下不能移动，因为两个通道分给了取头机构
            Chassis_Mode_Change(TAKEHEAD_MODE);
            break;
        default: break;
    }

    // 旧遥控器，不用就注释掉，这部分没有和云台对应起来，要用的话得参照新遥控器的模式切换思路改一下，如果只是纯底盘调试就可以不用管云台的
    // if(Remote_Pack.rc.s1 == SW_DOWN)
    // {
    //     if(Remote_Pack.rc.s2 == SW_DOWN)
    //         Chassis_Mode_Change(STOP_MODE);
    //     else if(Remote_Pack.rc.s2 == SW_MID)
    //         Chassis_Mode_Change(FOLLOW_MODE);
    //     else if(Remote_Pack.rc.s2 == SW_UP)
    //         Chassis_Mode_Change(SEPARATION_MODE);
    // }
    // if(Remote_Pack.rc.s1 == SW_MID)
    // {
    //     if(Remote_Pack.rc.s2 == SW_MID)
    //         Chassis_Mode_Change(RISE_MODE);
    // }
}
static void Shoot_Control_Set(void)
{
    Chassis_Mode_Change(STOP_MODE); // 云台发射模式下底盘保持停止模式，防止发射调试过程中意外操作底盘
}
static void MouseKey_Control_Set(void)
{
    if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_F)                     // 和云台一致，f切跟随
        Chassis_Mode_Change(FOLLOW_MODE);
    else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_R)                // 和云台一致，r切分离，但是重装的分离模式底盘是不能动的，因为分离模式下按键分给了云台在发射时微调
        Chassis_Mode_Change(SEPARATION_MODE);
    else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_B)                // 和云台一致，b切停止
        Chassis_Mode_Change(STOP_MODE);
    else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_G)                // 和云台一致，g切取头，底盘可以左右平移，但是不能前后动
        Chassis_Mode_Change(TAKEHEAD_MODE);
    else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_C)                // 云台c切跟随，底盘切抬升
        Chassis_Mode_Change(RISE_MODE);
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
            Shoot_Control_Set();
            break;
        case ST_RIGHT:
            Control_Mode = MOUSEKEY_CONTROL;
            MouseKey_Control_Set();
            break;
        default: break;
    }

    // switch(Remote_Pack.rc.s1)
    // {
    //     // 云台没写旧遥控的发射控制，底盘也不管
    //     case SW_DOWN:
    //     case SW_MID:
    //         Remote_Control_Set();
    //         break;
    //     case SW_UP:
    //         MouseKey_Control_Set();
    //         break;
    //     default: break;
    // }
}
/* ------------------------------- 底盘控制模式 --------------------------------- */

/* ------------------------------- 外部调用接口 --------------------------------- */
void Mode_Manager(void)
{
    // 下面这个if/else只在底盘单独调试的时候才把注释解掉，不然Remote_Update_Time会一直是0，导致底盘一直是停止模式
    if((HAL_GetTick() - Remote_Update_Time) > REMOTE_TIMEOUT_TIME)
        Chassis_Mode_Change(STOP_MODE);
    else
        Control_Mode_Select();
    Mode_Set();
    Chassis_Referee_Data_Send();    // 裁判系统数据本身更新就很慢，和模式任务放一起，以10ms周期发送
}

Chassis_Mode_enum Chassis_Mode_Get(void)
{
    return Chassis_Mode;
}
/* ------------------------------- 外部调用接口 --------------------------------- */
