#include "mode_manager.h"
#include "bsp_usart.h"
#include "esp32_receive.h"

static Mode_enum Mode, Mode_Last;
Motor_State_t Motor_State;
Control_Mode_enum Control_Mode;

static void Mode_Change(Mode_enum mode)
{
    if(Mode != mode) Mode_Last = Mode;
    Mode = mode;
}
// 这里把每个电机的开关的都独立开来方便调试
static void Motor_State_Change(bool yaw, bool pitch1, bool pitch2, bool pitch3, bool roll1, bool roll2, bool clamp)
{
    Motor_State.Yaw    = yaw;
	Motor_State.Pitch1 = pitch1;
	Motor_State.Pitch2 = pitch2;
	Motor_State.Pitch3 = pitch3;
	Motor_State.Roll1  = roll1;
	Motor_State.Roll2  = roll2;
	Motor_State.Clamp  = clamp;
}

static void Mode_Set(void)
{
    switch(Mode)
    {
        case STOP_MODE:
            Motor_State_Change(OFF, OFF, OFF, OFF, OFF, OFF, OFF);
            break;
        case CUSTOM_MODE:
        case HANDLE_MODE:
            Motor_State_Change(ON, ON, ON, ON, ON, ON, ON);
            break;
        default: break;
    }
}

/* ------------------------------- 机械臂控制模式 --------------------------------- */
static void Remote_Control_Set(void)
{
    if(!Remote_Input_Is_Fresh()) return;  // 保持当前模式，避免重复执行过期的模式键

    if(Esp32_Pack.key.a && !Esp32_Pack.key.b && !Esp32_Pack.key.x)
        Mode_Change(CUSTOM_MODE);
    if(Esp32_Pack.key.b && !Esp32_Pack.key.a && !Esp32_Pack.key.x)
        Mode_Change(STOP_MODE);
    if(Esp32_Pack.key.x && !Esp32_Pack.key.a && !Esp32_Pack.key.b)
        Mode_Change(HANDLE_MODE);
}
static void MouseKey_Control_Set(void)
{
    // CTRL+F 同时按下 → 手柄模式。必须放在最前面，否则下面的 F 单键会把这个组合键一起吃掉
    if((Remote_Pack.key.v & KEY_PRESSED_OFFSET_F) && (Remote_Pack.key.v & KEY_PRESSED_OFFSET_CTRL))
        Mode_Change(HANDLE_MODE);   // 比赛的时候肯定是用不了手柄的，加这个来当IDLE空闲，这个模式下机械臂会保持当前位置
    // 分别对应分离，跟随，抬升模式，都可以切换为自定义控制器模式
    else if(Remote_Pack.key.v & (KEY_PRESSED_OFFSET_R | KEY_PRESSED_OFFSET_F | KEY_PRESSED_OFFSET_C))
        Mode_Change(CUSTOM_MODE);
    else if(Remote_Pack.key.v & KEY_PRESSED_OFFSET_B)
        Mode_Change(STOP_MODE);
}

static void Control_Mode_Select(void)
{
    switch(Remote_Pack.rc.switch_toggle)
    {
        case ST_LEFT:
        case ST_MID:
            Control_Mode = REMOTE_CONTROL;
            Remote_Control_Set();
            break;
        case ST_RIGHT:
            Control_Mode = MOUSEKEY_CONTROL;
            MouseKey_Control_Set();
            break;
        default: break;
    }
}
/* ------------------------------- 机械臂控制模式 --------------------------------- */

void Mode_Manager(void)
{
    Control_Mode_Select();
    Control_Mode = REMOTE_CONTROL;  // 测试用，接新遥控器之后删除
	Mode_Set();
}

Mode_enum Mode_Get(void)
{
    return Mode;
}
