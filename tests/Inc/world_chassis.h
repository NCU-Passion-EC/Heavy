/**
 ******************************************************************************
 * @file    world_chassis.h
 * @brief   Chassis 底盘测试场景接口
 ******************************************************************************
 * @note    底盘的模式管理与控制只依赖三样外部量：
 *             Remote_Pack / Remote_Update_Time   遥控数据与在线计时（这里给定义）
 *             Yaw_Motor                          yaw 电机反馈（跟随模式 PID 的输入）
 *             Mode / Control_Mode / Switch_Var   在 mode_manager.c 内部
 *          电机反馈（四轮 + 抬升 + yaw）由用例直接写全局结构体，不再包装。
 ******************************************************************************
 */
#ifndef HEAVY_TEST_WORLD_CHASSIS_H
#define HEAVY_TEST_WORLD_CHASSIS_H

#include <stdint.h>

void world_chassis_reset(void);                    /* 归零 + 初始化 PID/目标 + 时钟归位 */

/* ---- 遥控器 ---- */
void world_set_toggle(uint8_t st);                 /* CNS 三档开关：ST_LEFT/ST_MID/ST_RIGHT */
void world_set_key(uint16_t bits);                 /* 键盘位图：KEY_PRESSED_OFFSET_* */
void world_set_mode_button(uint8_t mode_selection);/* LEFT/RIGHT/PAUSE/TRIGGER_BUTTON_PRESS */
void world_set_ch2_ch3(int16_t ch2, int16_t ch3);  /* 摇杆原始值（云台 0x110 直接写 Remote_Pack） */
void world_remote_stop_rx(uint32_t silent_ms);     /* 遥控数据已 silent_ms 没更新（断联） */
void world_remote_frame(void);                     /* 这一拍收到遥控（刷新在线计时） */

/* ---- 输入衰减 ---- */
void world_set_input_scale(float scale);           /* 遥控输入衰减系数（0~1），主机默认恒 1 */

/* ---- yaw 电机反馈 ---- */
void world_set_yaw_feedback(float pos_total);      /* yaw 电机总角度（跟随模式 PID 用） */

/* ---- 推进 ---- */
void world_run_mode(unsigned cycles);              /* 每周期 2ms，调 Mode_Manager（模式任务） */
void world_run_control(unsigned cycles);           /* 每周期 2ms，Motor_Config_Update + Motor_Control */
void world_run_ms(uint32_t ms);                    /* 等价推进 ms（模式 + 控制一起） */

uint32_t world_chassis_tick(void);

#endif /* HEAVY_TEST_WORLD_CHASSIS_H */
