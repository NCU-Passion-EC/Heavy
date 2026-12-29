/**
 ******************************************************************************
 * @file    world_gimbal.c
 * @brief   Gimbal 测试的"外部世界"：遥控器、IMU、视觉、电机反馈、BSP 替身
 ******************************************************************************
 * @note    被测的是 Gimbal/APP/Src 下的四个文件（mode_manager / monitor /
 *          motor_config / motor_control），它们依赖的东西分三类：
 *
 *            1) 别的 APP 文件里的全局量   —— 链接真实源码即可（motor_config.c 等）
 *            2) BSP/Core 层提供的全局量   —— 这里给出定义（Remote_Pack、IMU、minipc_rx）
 *            3) 纯硬件函数                —— 这里给出空实现（BSP_CAN_Tx_Process）
 *
 *          所以本文件相当于"用代码搭出来的一台云台"：测试可以任意摆布
 *          遥控器、IMU、视觉和电机反馈，然后看 APP 层怎么反应。
 *
 *          唯一被故意简化的是 Remote_Input_Get_Scale()（遥控输入衰减系数）：
 *          真实实现要读 HAL tick 做衰减，属于 BSP 层，硬件联调时验证；
 *          这里做成可注入的常量，默认 1.0，用来单独验证"衰减为 0 时不再累加目标"。
 ******************************************************************************
 */
#include <string.h>

#include "hal_compat.h"
#include "stub_hal.h"
#include "imu.h"
#include "motor_control.h"
#include "motor_config.h"
#include "mode_manager.h"
#include "monitor.h"
#include "remote_data.h"
#include "communication.h"
#include "bsp_usart.h"
#include "bsp_can.h"
#include "world_gimbal.h"

/*==============================================================================
 * 被 APP 层当作"硬件真相"的全局量
 *============================================================================*/

Remote_Pack_t          Remote_Pack;
volatile uint32_t      Remote_Update_Time;
volatile uint32_t      Remote_Rx_Err_Cnt;
volatile uint32_t      VT13_Rx_Time;
IMU_t                  IMU;

/* minipc_rx / minipc_tx / Minipc_Rx_Buffer / Minipc_Rx_*_Cnt 已经由
 * Gimbal/APP/Src/communication.c 自己定义（它进了 gimbal_test 的源码列表），
 * 这里不能再定义一份，否则重复符号。
 * last_minipc_rx 和 minipc_tx_mode 目前没有代码使用，保留只为和头文件的 extern 对上。 */
Minipc_Rx_Struct       last_minipc_rx;
uint8_t                minipc_tx_mode;

/* CAN 发送兜底函数：主机上没有硬件队列，直接忽略。
 * 真正发出的控制帧已经由假 RM_Bus_Send 录下来了（见 tests/Src/test_bus.c）。 */
void BSP_CAN_Tx_Process(void)
{
}

/*==============================================================================
 * 遥控输入衰减：主机侧不衰减，测试可注入
 *============================================================================*/

static float    s_input_scale = 1.0f;
static uint32_t s_cycle;
static int      s_remote_online = 1;   /* 1 = 遥控器在持续发帧（真实情况） */

void Remote_Input_Scale_Update(void)
{
    /* 真实实现在 bsp_usart.c 里按 HAL tick 做 80ms 保持 + 40ms 衰减，
       这部分属于 BSP/时序，不适合在主机上假装验证。 */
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

void world_gimbal_reset(void)
{
    memset(&Remote_Pack, 0, sizeof(Remote_Pack));
    memset(&IMU, 0, sizeof(IMU));
    memset(&minipc_rx, 0, sizeof(minipc_rx));
    memset(&last_minipc_rx, 0, sizeof(last_minipc_rx));
    memset(&minipc_tx, 0, sizeof(minipc_tx));
    /* 通信模块的运行态计数：不清会把上一个用例的收发记录带过来 */
    Minipc_Rx_Ok_Cnt = 0U;
    Minipc_Rx_Err_Cnt = 0U;
    Minipc_Rx_Time = 0U;
    /* 三条广播的分频计数也要归零：否则本用例下发帧数会带上一个用例的分频相位，
       按帧数做精确断言的用例（如 case_stop_mode_sends_zero_torque）会随机差一帧 */
    Gimbal_Communication_Cnt_Reset();
    memset(&Switch_Var, 0, sizeof(Switch_Var));
    memset(&Detection_Flag, 0, sizeof(Detection_Flag));

    /* 这三个是 motor_control.c 里的全局量，必须一起清：
       否则上一个用例打的弹、反转标志、目标角会漏到下一个用例里 */
    memset(&Shoot_Heat_Data, 0, sizeof(Shoot_Heat_Data));
    memset(&Gimbal_Target_Angle, 0, sizeof(Gimbal_Target_Angle));
    Reverse_Flag = false;

    memset(&Yaw_Motor, 0, sizeof(Yaw_Motor));
    memset(&Pitch_Motor, 0, sizeof(Pitch_Motor));
    memset(&Dial_Motor, 0, sizeof(Dial_Motor));
    memset(&Friction_Motor_L1, 0, sizeof(Friction_Motor_L1));
    memset(&Friction_Motor_R1, 0, sizeof(Friction_Motor_R1));
    memset(&Friction_Motor_M1, 0, sizeof(Friction_Motor_M1));
    memset(&Friction_Motor_L2, 0, sizeof(Friction_Motor_L2));
    memset(&Friction_Motor_R2, 0, sizeof(Friction_Motor_R2));
    memset(&Friction_Motor_M2, 0, sizeof(Friction_Motor_M2));

    minipc_tx_mode = 0;
    s_input_scale  = 1.0f;
    s_cycle        = 0U;
    s_remote_online = 1;

    stub_tick_set(1000U);                 /* 从 1s 起跳，避免 0 被当成"从未收到" */
    Remote_Update_Time = stub_tick_now(); /* 上电即有遥控数据 */
    VT13_Rx_Time       = stub_tick_now(); /* 图传链路也在线，否则 0x110 的链路位图会缺 bit3 */
    Minipc_Rx_Time     = stub_tick_now(); /* 视觉同理，避免上电瞬间判成离线 */
    stub_uart_tx_reset();

    /* 电机反馈：先给一个"正常在线"的初值，Error=1 表示无故障 */
    Yaw_Motor.Error   = 1U;
    Pitch_Motor.Error = 1U;
    Dial_Motor.Error  = 1U;

    Motor_Config_Init();                  /* 真实初始化：PID 参数、目标指针、上电目标角 */
}

void world_remote_frame(void)
{
    /* 模拟"这一拍收到了遥控数据" */
    s_remote_online    = 1;
    Remote_Update_Time = stub_tick_now();
}

void world_remote_stop_rx(uint32_t silent_ms)
{
    /* 之后不再刷新时间戳，让最近一次数据停留在 silent_ms 毫秒之前，
       用于触发断联判定（注意：这与"遥控器没电了"是同一件事） */
    s_remote_online    = 0;
    Remote_Update_Time = stub_tick_now() - silent_ms;
}

void world_set_toggle(uint8_t st)
{
    Remote_Pack.rc.switch_toggle = st;
}

void world_set_key(uint16_t bits)
{
    Remote_Pack.key.v = bits;
    /* APP 层读的是拆分后的单键标志，这里按位图同步展开 */
    Remote_Pack.key.press_w     = (uint8_t)((bits & KEY_PRESSED_OFFSET_W) != 0U);
    Remote_Pack.key.press_s     = (uint8_t)((bits & KEY_PRESSED_OFFSET_S) != 0U);
    Remote_Pack.key.press_a     = (uint8_t)((bits & KEY_PRESSED_OFFSET_A) != 0U);
    Remote_Pack.key.press_d     = (uint8_t)((bits & KEY_PRESSED_OFFSET_D) != 0U);
    Remote_Pack.key.press_shift = (uint8_t)((bits & KEY_PRESSED_OFFSET_SHIFT) != 0U);
    Remote_Pack.key.press_ctrl  = (uint8_t)((bits & KEY_PRESSED_OFFSET_CTRL) != 0U);
    Remote_Pack.key.press_q     = (uint8_t)((bits & KEY_PRESSED_OFFSET_Q) != 0U);
    Remote_Pack.key.press_e     = (uint8_t)((bits & KEY_PRESSED_OFFSET_E) != 0U);
    Remote_Pack.key.press_r     = (uint8_t)((bits & KEY_PRESSED_OFFSET_R) != 0U);
    Remote_Pack.key.press_f     = (uint8_t)((bits & KEY_PRESSED_OFFSET_F) != 0U);
    Remote_Pack.key.press_g     = (uint8_t)((bits & KEY_PRESSED_OFFSET_G) != 0U);
    Remote_Pack.key.press_z     = (uint8_t)((bits & KEY_PRESSED_OFFSET_Z) != 0U);
    Remote_Pack.key.press_x     = (uint8_t)((bits & KEY_PRESSED_OFFSET_X) != 0U);
    Remote_Pack.key.press_c     = (uint8_t)((bits & KEY_PRESSED_OFFSET_C) != 0U);
    Remote_Pack.key.press_v     = (uint8_t)((bits & KEY_PRESSED_OFFSET_V) != 0U);
    Remote_Pack.key.press_b     = (uint8_t)((bits & KEY_PRESSED_OFFSET_B) != 0U);
}

void world_set_mouse(uint8_t left, uint8_t right, uint8_t mid, int16_t dx, int16_t dy)
{
    Remote_Pack.mouse.press_l = left;
    Remote_Pack.mouse.press_r = right;
    Remote_Pack.mouse.press_mid = mid;
    Remote_Pack.mouse.x = dx;
    Remote_Pack.mouse.y = dy;
}

void world_set_trigger(uint8_t pressed)
{
    Remote_Pack.rc.trigger_button = pressed;
}

void world_set_mode_button(uint8_t mode_selection)
{
    Remote_Pack.rc.mode_selection = mode_selection;
}

void world_set_sticks(float ch0, float ch1)
{
    Remote_Pack.rc.std_ch0 = ch0;
    Remote_Pack.rc.std_ch1 = ch1;
}

void world_set_imu(float yaw_total, float pitch, float gyro_z, float gyro_y)
{
    IMU.yaw_total = yaw_total;
    IMU.pitch     = pitch;
    IMU.gyro[2]   = gyro_z;
    IMU.gyro[1]   = gyro_y;
}

void world_set_vision(uint8_t state, float yaw, float pitch, uint8_t fire)
{
    minipc_rx.state_flag        = state;
    minipc_rx.yaw_vision_angle  = yaw;
    minipc_rx.pitch_vision_angle = pitch;
    minipc_rx.fire_status       = fire;
}

void world_set_gimbal_feedback(float yaw_total, float pitch_total, float yaw_vel, float pitch_vel)
{
    Yaw_Motor.Pos_Total   = yaw_total;
    Yaw_Motor.Vel         = yaw_vel;
    Pitch_Motor.Pos_Total = pitch_total;
    Pitch_Motor.Vel       = pitch_vel;
}

void world_set_dial_feedback(float pos_total, float vel, float torque)
{
    Dial_Motor.Pos_Total = pos_total;
    Dial_Motor.Vel       = vel;
    Dial_Motor.Tor       = torque;
}

void world_set_friction_speed(float first_rpm, float second_rpm)
{
    /* 两级摩擦轮各三个电机：L / R / M。
       转向约定（与 motor_config.c 的 Motor_Target_Update 一致）：
       左侧反向（目标为负），中间与右侧同向（目标为正）。
       所以"已经跟到位"的反馈必须按这个符号喂，否则 PID 误差会差两倍目标值，
       Monitor 的到速判定永远不会成立。 */
    Friction_Motor_L1.speed_rpm = (int16_t)(-first_rpm);
    Friction_Motor_M1.speed_rpm = (int16_t)(first_rpm);
    Friction_Motor_R1.speed_rpm = (int16_t)(first_rpm);

    Friction_Motor_L2.speed_rpm = (int16_t)(-second_rpm);
    Friction_Motor_M2.speed_rpm = (int16_t)(second_rpm);
    Friction_Motor_R2.speed_rpm = (int16_t)(second_rpm);
}

/*==============================================================================
 * 任务推进：按固件里四个任务的周期组成一个"控制周期"
 *   Mode_Task    2ms  -> Mode_Manager()
 *   Control_Task 2ms  -> Motor_Config_Update()（含 Motor_Data_Update）+ Motor_Control()
 *   Monitor_Task 10ms -> Monitor()
 *
 *   顺序固定为 Monitor -> Mode_Manager -> Motor_Config_Update -> Motor_Control：
 *   模式决策先于数据更新，保证本周期扳机请求在同一次 Motor_Data_Update 内被消费
 *============================================================================*/

void world_run(unsigned cycles)
{
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        if (s_remote_online != 0) {
            /* 遥控器正常工作时每 2ms 都有一帧新数据 */
            Remote_Update_Time = stub_tick_now();
            VT13_Rx_Time       = stub_tick_now();
        }

        if ((s_cycle % 5U) == 0U) {
            Monitor();              /* 10ms 一次，和固件的 MONITOR_TASK_PERIOD 对齐 */
        }
        Mode_Manager();
        Motor_Config_Update();
        Motor_Control();
        s_cycle++;
    }
}

void world_run_ms(uint32_t ms)
{
    world_run(ms / 2U);
}
