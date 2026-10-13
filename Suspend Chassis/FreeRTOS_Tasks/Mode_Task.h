#ifndef _MODE_TASK_H_
#define _MODE_TASK_H_

#include "stdint.h"

#define MODE_TASK_PERIOD 1
#define ON  1
#define OFF 0

#define BALANCE_EXIT_TH    0.00f    // 退出阈值
#define BALANCE_ENTER_TH   0.05f     // 进入阈值

typedef struct
{
    uint8_t Joint_Motor;
    uint8_t Wheel_Motor;
    
} Switch_Var_t;

typedef enum
{
    BALANCE_MODE = 0x00,   // 平衡模式
    TwistFB_MODE = 0x01,   // 前后扭腰模式
    TwistLR_MODE = 0x02,   // 左右扭腰模式
    HAdjust_MODE = 0x03,   // 高度调节模式
	StepCLB_Mode = 0x04,   // 上台阶模式

} Move_Mode_t;  // 底盘的运动模式

typedef enum
{
    Roll_PSlant  = 0x01,    // 向roll的正向倾斜
    Roll_NSlant  = 0x02,    // 向roll的负向倾斜
    Pitch_PSlant = 0x03,    // 向pitch的正向倾斜
    Pitch_NSlant = 0x04,    // 向pitch的负向倾斜

} Slant_State;  // 底盘的倾斜状态

typedef enum
{
    READY          = 0x00,        
    START_CLIMBING = 0x01,      // 开始上台阶
    KEEP_CLIMBING  = 0x02,      // 保持上台阶
    END_CLIMBING   = 0x03,      // 结束上台阶

} Step_State;  // 上台阶子状态

void Chassis_Mode_Change(uint8_t Mode);

#endif
