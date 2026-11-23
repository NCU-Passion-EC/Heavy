/**
 ******************************************************************************
 * @file    world_gimbal.h
 * @brief   Gimbal 测试场景搭建接口（遥控器 / IMU / 视觉 / 电机反馈 / 时钟）
 ******************************************************************************
 * @note    用例的写法统一是"摆场景 -> 推进若干个控制周期 -> 断言状态"，
 *          不直接调用内部 static 函数，也不检查中间变量，
 *          这样重构 APP 层时测试不会被推翻，行为变了才会响。
 ******************************************************************************
 */
#ifndef HEAVY_TEST_WORLD_GIMBAL_H
#define HEAVY_TEST_WORLD_GIMBAL_H

#include <stdint.h>

/* ---- 场景 ---- */
void world_gimbal_reset(void);                       /* 全部归零 + 初始化 PID/目标 + 时钟归位 */

/* ---- 遥控器 ---- */
void world_remote_frame(void);                       /* 这一拍收到了遥控数据 */
void world_remote_stop_rx(uint32_t silent_ms);       /* 遥控数据已经 silent_ms 没更新 */
void world_set_input_scale(float scale);             /* 遥控输入衰减系数（0~1） */
void world_set_toggle(uint8_t st);                   /* CNS 三档开关：ST_LEFT/ST_MID/ST_RIGHT */
void world_set_key(uint16_t bits);                   /* 键盘位图：KEY_PRESSED_OFFSET_* */
void world_set_mouse(uint8_t left, uint8_t right, uint8_t mid, int16_t dx, int16_t dy);
void world_set_trigger(uint8_t pressed);
void world_set_mode_button(uint8_t mode_selection);  /* LEFT/RIGHT/PAUSE/TRIGGER_BUTTON_PRESS */
void world_set_sticks(float ch0, float ch1);         /* 已标准化的摇杆量，-1~+1 */

/* ---- 传感器 ---- */
void world_set_imu(float yaw_total, float pitch, float gyro_z, float gyro_y);
void world_set_vision(uint8_t state, float yaw, float pitch, uint8_t fire);

/* ---- 电机反馈 ---- */
void world_set_gimbal_feedback(float yaw_total, float pitch_total, float yaw_vel, float pitch_vel);
void world_set_dial_feedback(float pos_total, float vel, float torque);
void world_set_friction_speed(float first_rpm, float second_rpm);

/* ---- 推进 ---- */
void world_run(unsigned cycles);                     /* 每周期 2ms，Monitor 每 5 周期一次 */
void world_run_ms(uint32_t ms);

#endif /* HEAVY_TEST_WORLD_GIMBAL_H */
