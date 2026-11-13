/**
 ******************************************************************************
 * @file    stub_hal.h
 * @brief   主机侧时基控制（测试专用，不进固件）
 ******************************************************************************
 */
#ifndef HEAVY_TEST_STUB_HAL_H
#define HEAVY_TEST_STUB_HAL_H

#include <stdint.h>

/** @brief 把 HAL_GetTick() 直接设成 ms（用例开始前用） */
void stub_tick_set(uint32_t ms);

/** @brief 时钟前进 ms（模拟一个任务周期） */
void stub_tick_advance(uint32_t ms);

/** @brief 当前虚拟时刻 */
uint32_t stub_tick_now(void);

#endif /* HEAVY_TEST_STUB_HAL_H */
