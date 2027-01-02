/**
 ******************************************************************************
 * @file    world_chassis.c
 * @brief   Chassis 测试的外部世界：遥控器全局量 + 电机反馈 + 任务推进
 ******************************************************************************
 * @note    底盘依赖的外部量：
 *             Remote_Pack / Remote_Update_Time / Remote_Rx_Err_Cnt
 *               由 BSP 层 bsp_usart.c 定义，这里给出主机侧定义。
 *             LF/RF/RR/LR_Wheel_Motor、F/RM/LM/RR/LR_Rise_Motor、Yaw_Motor
 *               电机反馈全局量，用例直接写字段。
 *             BSP_CAN_Init / BSP_CAN_Tx_Process
 *               纯硬件函数，这里空实现（真正发出的帧由假 RM_Bus_Send 录下）。
 *          唯一被故意简化的是 Remote_Input_Get_Scale()：真实衰减时序在 BSP，
 *          主机上保持 1.0，需要衰减场景时由用例注入。
 ******************************************************************************
 */
#include <string.h>

#include "hal_compat.h"
#include "stub_hal.h"
#include "bsp_usart.h"
#include "bsp_can.h"
#include "remote_data.h"
#include "mode_manager.h"
#include "motor_config.h"
#include "motor_control.h"
#include "communication.h"
#include "world_chassis.h"

/* ---- BSP 层全局量（主机侧定义）---- */
Remote_Pack_t     Remote_Pack;
volatile uint32_t Remote_Update_Time;
volatile uint32_t Remote_Rx_Err_Cnt;

/* 电机反馈全局量由 motor_config.c 定义（motor_config.h 里 extern 声明），
 * 这里不再重复定义，直接通过 include 拿到 extern 声明。 */

static uint32_t s_tick_base;
static float    s_input_scale = 1.0f;
static unsigned s_remote_online = 1U;

/*==============================================================================
 * 纯硬件函数空实现
 *============================================================================*/
void BSP_CAN_Init(void)
{
    /* 主机侧没有 CAN 控制器，初始化是空操作 */
}

void BSP_CAN_Tx_Process(void)
{
    /* 真实现实里把发送队列里的帧搬进 CAN 邮箱；
     * 主机上帧已经被假 RM_Bus_Send 录下，这里什么都不用做 */
}

/*==============================================================================
 * 遥控输入衰减替身
 *============================================================================*/
void Remote_Input_Scale_Update(void)
{
    /* 真实衰减在 Chassis/BSP/Src/bsp_usart.c，属于 BSP 时序，主机不假装验证 */
}

float Remote_Input_Get_Scale(void)
{
    return s_input_scale;
}

void world_set_input_scale(float scale)
{
    s_input_scale = scale;
}

/*==============================================================================
 * 场景搭建
 *============================================================================*/
void world_chassis_reset(void)
{
    memset(&Remote_Pack, 0, sizeof(Remote_Pack));
    memset(&LF_Wheel_Motor, 0, sizeof(LF_Wheel_Motor));
    memset(&RF_Wheel_Motor, 0, sizeof(RF_Wheel_Motor));
    memset(&RR_Wheel_Motor, 0, sizeof(RR_Wheel_Motor));
    memset(&LR_Wheel_Motor, 0, sizeof(LR_Wheel_Motor));
    memset(&F_Rise_Motor, 0, sizeof(F_Rise_Motor));
    memset(&RM_Rise_Motor, 0, sizeof(RM_Rise_Motor));
    memset(&LM_Rise_Motor, 0, sizeof(LM_Rise_Motor));
    memset(&RR_Rise_Motor, 0, sizeof(RR_Rise_Motor));
    memset(&LR_Rise_Motor, 0, sizeof(LR_Rise_Motor));
    memset(&Yaw_Motor, 0, sizeof(Yaw_Motor));

    /* 全局量（mode_manager.c 里非 static 的那三个）复位；
     * Chassis_Mode 是 static，由后续 Mode_Manager 根据零输入收敛到 STOP */
    Switch_Var.Wheel  = OFF;
    Switch_Var.Rise   = OFF;
    Switch_Var.F_Rise = OFF;
    Switch_Var.M_Rise = OFF;
    Switch_Var.R_Rise = OFF;
    Control_Mode      = REMOTE_CONTROL;
    Rise_State        = FR_PUSH;

    /* 抬升堵转锁存标志与确认计数（motor_config.c 的全局量，Motor_Config_Init 不清） */
    F_Rise.stall  = RM_Rise.stall = LM_Rise.stall = false;
    RR_Rise.stall = LR_Rise.stall = false;
    F_Rise.stall_cnt  = RM_Rise.stall_cnt = LM_Rise.stall_cnt = 0;
    RR_Rise.stall_cnt = LR_Rise.stall_cnt = 0;

    s_input_scale   = 1.0f;
    s_remote_online = 1U;

    stub_tick_set(1000U);
    s_tick_base      = stub_tick_now();
    Remote_Update_Time = stub_tick_now();  /* 上电即有遥控数据 */

    Motor_Config_Init();                    /* 真实初始化：PID 参数 + 目标归位 */
}

void world_remote_frame(void)
{
    s_remote_online    = 1U;
    Remote_Update_Time = stub_tick_now();
}

void world_remote_stop_rx(uint32_t silent_ms)
{
    s_remote_online    = 0U;
    Remote_Update_Time = stub_tick_now() - silent_ms;
}

void world_set_toggle(uint8_t st)
{
    Remote_Pack.rc.switch_toggle = st;
}

void world_set_key(uint16_t bits)
{
    Remote_Pack.key.v = bits;
}

void world_set_mode_button(uint8_t mode_selection)
{
    Remote_Pack.rc.mode_selection = mode_selection;
}

void world_set_ch2_ch3(int16_t ch2, int16_t ch3)
{
    Remote_Pack.rc.ch2 = ch2;
    Remote_Pack.rc.ch3 = ch3;
}

void world_set_yaw_feedback(float pos_total)
{
    Yaw_Motor.Pos_Total = pos_total;
}

/*==============================================================================
 * 任务推进
 *============================================================================*/
void world_run_mode(unsigned cycles)
{
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        if (s_remote_online != 0U) {
            Remote_Update_Time = stub_tick_now();
        }
        Mode_Manager();
    }
}

void world_run_control(unsigned cycles)
{
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        Motor_Config_Update();
        Motor_Control();
    }
}

void world_run_ms(uint32_t ms)
{
    unsigned cycles = ms / 2U;
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        if (s_remote_online != 0U) {
            Remote_Update_Time = stub_tick_now();
        }
        /* 模式任务与控制任务各跑一次，顺序与固件两个任务并发等价 */
        Mode_Manager();
        Motor_Config_Update();
        Motor_Control();
    }
}

uint32_t world_chassis_tick(void)
{
    return stub_tick_now() - s_tick_base;
}
