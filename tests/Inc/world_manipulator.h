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

/** @brief 把一批原始字节交给解析器（等价于串口空闲中断里的那一次调用） */
void world_manipulator_feed(const uint8_t *buf, uint16_t len);

/** @brief 清零"解出帧数"统计，方便断言单批解了几帧 */
void world_manipulator_drain(void);

void world_manipulator_run(unsigned cycles);     /* 每周期 2ms 调一次 Mode_Manager */
void world_manipulator_run_ms(uint32_t ms);

uint32_t world_manipulator_tick(void);

#endif /* HEAVY_TEST_WORLD_MANIPULATOR_H */
