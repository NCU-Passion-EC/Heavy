#include "mode_manager.h"
#include "bsp_key.h"
#include "bsp_encoder.h"
#include "motor_control.h"
#include "manipulator_comm.h"

#define ENCODER_RANGE  80  //限制编码器范围

ControlMode_e current_mode = FREE_MODE; // 全局变量，方便调试

// 内部函数，处理按键切模式
static void Handle_Mode_Change(void)
{
    if (BSP_Key_GetEvent(KEY_ID_MODE) == KEY_EVENT_PRESSED) 
    {
        Lock_Pos_Get(); // 切换前的动作
    
        // 切换模式
        if (current_mode == FREE_MODE)  current_mode = LOCK_MODE;
        else                            current_mode = FREE_MODE;
    }
}

// 内部函数，处理编码器
static void Handle_Encoder_Control(void)
{
    // 如果只在 LOCK_MODE 下允许编码器调参，可以在这里加 if (current_mode == LOCK_MODE)
    int32_t raw_total = BSP_Encoder_GetTotal();
    
    // 限幅
    int32_t clamped_pos = raw_total;
    if (clamped_pos >  ENCODER_RANGE) clamped_pos =  ENCODER_RANGE;
    if (clamped_pos < -ENCODER_RANGE) clamped_pos = -ENCODER_RANGE;
    
    Clamp_Target_Get(clamped_pos, ENCODER_RANGE); // 获取夹爪目标位置
}

// 对外核心接口：统一调度
void Mode_Update(void)
{
    Handle_Mode_Change();      // 处理按键输入
    Handle_Encoder_Control();  // 处理编码器输入
    
    // 根据当前模式对电机目标位置进行赋值
    switch(current_mode)
    {
        case FREE_MODE:     // 自由模式
            FreeMode_Pos_Set();
            break;
        
        case LOCK_MODE:     // 锁定模式
            LockMode_Pos_Set();
            break;
            
        default:
            break;
    }
}

// 提供给外部查询当前状态的接口（如果其他任务需要知道）
ControlMode_e Mode_GetCurrentMode(void)
{
    return current_mode;
}
