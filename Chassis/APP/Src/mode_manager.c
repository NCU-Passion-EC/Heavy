#include "mode_manager.h"
#include "motor_control.h"
#include "bsp_usart.h"
#include "remote_data.h"

Switch_Var_t Switch_Var;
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
            Motor_Switch(ON, OFF);
            break;
        case SEPARATION_MODE:
            Motor_Switch(ON, OFF);
            break;
        case RISE_MODE:
            Motor_Switch(ON, ON);
        default: break;
    }
}

static void Chassis_Mode_Select(void)
{
    if(Remote_Pack.rc.s1 == SW_DOWN)
    {
        if(Remote_Pack.rc.s2 == SW_DOWN)
            Chassis_Mode_Change(STOP_MODE);
        else if(Remote_Pack.rc.s2 == SW_MID)
            Chassis_Mode_Change(FOLLOW_MODE);
        else if(Remote_Pack.rc.s2 == SW_UP)
            Chassis_Mode_Change(SEPARATION_MODE);
    }
    if(Remote_Pack.rc.s1 == SW_MID)
    {
        if(Remote_Pack.rc.s2 == SW_MID)
            Chassis_Mode_Change(RISE_MODE);
    }
}

void Mode_Manager(void)
{
    if((HAL_GetTick() - Remote_Update_Time) > REMOTE_TIMEOUT_TIME)
        Chassis_Mode_Change(STOP_MODE);
    else
        Chassis_Mode_Select();
    Mode_Set();
}

Chassis_Mode_enum Chassis_Mode_Get(void)
{
    return Chassis_Mode;
}
