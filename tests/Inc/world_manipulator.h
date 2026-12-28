/**
 ******************************************************************************
 * @file    world_manipulator.h
 * @brief   Manipulator 测试场景接口
 ******************************************************************************
 */
#ifndef HEAVY_TEST_WORLD_MANIPULATOR_H
#define HEAVY_TEST_WORLD_MANIPULATOR_H

#include <stdint.h>

void world_manipulator_reset(void);

/** @brief 将原始字节写入各自的 DMA 缓冲区，触发真实的串口接收回调 */
void world_manipulator_feed(const uint8_t *buf, uint16_t len);
void world_manipulator_feed_vt13(const uint8_t *buf, uint16_t len);

/** @brief 清零"解出帧数"统计，方便断言单批解了几帧 */
void world_manipulator_drain(void);

void world_manipulator_run(unsigned cycles);     /* 每周期 2ms 调一次 Mode_Manager */
void world_manipulator_run_ms(uint32_t ms);

/** @brief 调一次 Motor_Config_Init，模拟 Control_Task 启动 */
void world_manipulator_control_init(void);

/** @brief 每周期推进 2ms，依次调用 Motor_Config_Update 和 Mode_Manager */
void world_manipulator_run_control(unsigned cycles);

uint32_t world_manipulator_tick(void);

#endif /* HEAVY_TEST_WORLD_MANIPULATOR_H */
