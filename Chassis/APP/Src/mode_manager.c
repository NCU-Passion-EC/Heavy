#include "mode_manager.h"
#include "motor_control.h"
#include "bsp_usart.h"
#include "remote_data.h"
#include "communication.h"

Switch_Var_t Switch_Var;
Chassis_Control_Mode_enum Control_Mode;
Rise_Mode_enum Rise_State;
static Chassis_Mode_enum Chassis_Mode, Chassis_Mode_Last;

static void Motor_Switch(bool wheel, bool rise)
{
    Switch_Var.Wheel = wheel;
	Switch_Var.Rise  = rise;
}
// 传入-ON、OFF、ON，符号表示方向的区别，跟电机实际装配相关
static void Rise_Mode_Switch(int8_t f, int8_t m, int8_t r)
{
    Switch_Var.F_Rise = f;
    Switch_Var.M_Rise = m;
    Switch_Var.R_Rise = r;
}
static void Chassis_Mode_Change(Chassis_Mode_enum mode)
{
    if (Chassis_Mode == mode)
        return;

    Chassis_Mode_Last = Chassis_Mode;
    Chassis_Mode = mode;

    if(mode == RISE_MODE)
        Rise_State = FR_PUSH;   // 只在刚切换到抬升模式的时候执行一次
    else
        Rise_Mode_Switch(OFF, OFF, OFF);
}

static void Rise_Mode_Set(void)
{
    switch(Rise_State)
    {
        case FR_PUSH:
            Rise_Mode_Switch(-ON, OFF, -ON);
            break;
        case F_PULL:
            Rise_Mode_Switch(ON, OFF, OFF);
            break;
        case FM_PUSH:
            Rise_Mode_Switch(-ON, -ON, OFF);
            break;
        case FM_PULL:
            Rise_Mode_Switch(ON, ON, OFF);
            break;
        case FR_PULL:
            Rise_Mode_Switch(ON, OFF, ON);
            break;
        default: break;
    }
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
            Rise_Mode_Set();
            break;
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
    if(Remote_Pack.rc.s1 == SW_DOWN)
    {
        if(Remote_Pack.rc.s2 == SW_DOWN)
            Chassis_Mode_Change(STOP_MODE);
        else if(Remote_Pack.rc.s2 == SW_MID)
            Chassis_Mode_Change(FOLLOW_MODE);
        else if(Remote_Pack.rc.s2 == SW_UP)
            Chassis_Mode_Change(SEPARATION_MODE);
    }
    // 专门逐步调抬升的时候用的
    if(Remote_Pack.rc.s1 == SW_UP)
    {
        if(Remote_Pack.rc.s2 == SW_UP)
            Chassis_Mode_Change(RISE_MODE);
        else if(Remote_Pack.rc.s2 == SW_MID)
            Rise_State = F_PULL;
        else if(Remote_Pack.rc.s2 == SW_DOWN)
            Rise_State = FM_PUSH;
    }
    if(Remote_Pack.rc.s1 == SW_MID)
    {
        if(Remote_Pack.rc.s2 == SW_DOWN)
            Rise_State = FM_PULL;
        else if(Remote_Pack.rc.s2 == SW_UP)
            Rise_State = FR_PULL;
    }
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
}

Chassis_Mode_enum Chassis_Mode_Get(void)
{
    return Chassis_Mode;
}
/* ------------------------------- 外部调用接口 --------------------------------- */
