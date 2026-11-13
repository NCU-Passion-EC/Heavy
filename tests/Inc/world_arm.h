/**
 ******************************************************************************
 * @file    world_arm.h
 * @brief   Custom-Controller 测试场景接口
 ******************************************************************************
 */
#ifndef HEAVY_TEST_WORLD_ARM_H
#define HEAVY_TEST_WORLD_ARM_H

#include <stdint.h>

#define ARM_JOINT_NUM 7

void world_arm_reset(void);

/** @brief 设置前 6 个关节的反馈角度（顺序：yaw / pitch1 / pitch2 / pitch3 / roll1 / roll2） */
void world_arm_set_joints(const float angles[ARM_JOINT_NUM]);

/** @brief 设置夹爪角度（Custom_Paking 里第 7 个 float 直接用 Clamp_Pos_Delta） */
void world_arm_set_clamp(uint8_t unused, float value);

/** @brief 模拟 DMA 忙 / 空闲 */
void world_arm_set_dma_busy(int busy);

/** @brief 取最近一次 DMA 发出的缓冲与长度 */
const uint8_t *world_arm_last_tx(uint16_t *len);

/** @brief DMA 发送被调用了几次 */
uint32_t world_arm_tx_count(void);

void world_arm_tick_advance(uint32_t ms);

#endif /* HEAVY_TEST_WORLD_ARM_H */
