/**
 ******************************************************************************
 * @file    world_arm.c
 * @brief   Custom-Controller 测试的外部世界：电机反馈 + DMA 发送替身
 ******************************************************************************
 * @note    Custom-Controller 的核心是 manipulator_comm.c：
 *          它把 7 个关节电机角度打成 0x0311 帧发给 Gimbal。
 *
 *          所以这里的替身只做两件事：
 *            1) 给出七个电机的"反馈角度"（测试想设多少设多少）；
 *            2) 把 DMA_USART_Tx_Data() 的调用录下来，
 *               这样"限频 20ms""DMA 忙时不发"都能直接验证。
 ******************************************************************************
 */
#include <string.h>

#include "hal_compat.h"
#include "stub_hal.h"
#include "motor_config.h"
#include "manipulator_comm.h"
#include "bsp_usart.h"
#include "world_arm.h"

/*==============================================================================
 * 七个关节电机的反馈（真实定义在 Custom-Controller/APP/Src/motor_config.c）
 *============================================================================*/
GM6020_motor_measure_t Yaw_Motor;
M3508_motor_measure_t  Pitch1_Motor, Pitch2_Motor, Roll1_Motor, Roll2_Motor;
M2006_motor_measure_t  Pitch3_Motor;

/* 这两个 Motor_Config_t 只在电机控制里用，通信模块不碰，给个定义保证链接完整 */
Motor_Config_t Yaw, Pitch1, Pitch2, Pitch3, Roll1, Roll2;

/*==============================================================================
 * DMA 发送替身：录下最近一帧
 *============================================================================*/
static uint8_t  s_tx_buf[ARM_TX_LEN * 3U];
static uint16_t s_tx_len;
static uint32_t s_tx_count;
static int      s_tx_busy;

uint8_t DMA_USART_Tx_Is_Busy(void)
{
    return (uint8_t)(s_tx_busy != 0);
}

void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, uint8_t *buffer, uint32_t size)
{
    (void)huart;

    if (size <= sizeof(s_tx_buf)) {
        memcpy(s_tx_buf, buffer, size);
        s_tx_len = (uint16_t)size;
    }
    s_tx_count++;
}

void world_arm_reset(void)
{
    memset(&Yaw_Motor, 0, sizeof(Yaw_Motor));
    memset(&Pitch1_Motor, 0, sizeof(Pitch1_Motor));
    memset(&Pitch2_Motor, 0, sizeof(Pitch2_Motor));
    memset(&Pitch3_Motor, 0, sizeof(Pitch3_Motor));
    memset(&Roll1_Motor, 0, sizeof(Roll1_Motor));
    memset(&Roll2_Motor, 0, sizeof(Roll2_Motor));

    s_tx_len   = 0U;
    s_tx_count = 0U;
    s_tx_busy  = 0;
    memset(s_tx_buf, 0, sizeof(s_tx_buf));

    stub_tick_set(1000U);
    Arm_Comm_Init();
}

void world_arm_set_joints(const float angles[ARM_ANGLE_NUM])
{
    Yaw_Motor.total_angle_rad             = angles[0];
    Pitch1_Motor.output_total_angle_rad   = angles[1];
    Pitch2_Motor.output_total_angle_rad   = angles[2];
    Pitch3_Motor.output_total_angle_rad   = angles[3];
    Roll1_Motor.total_angle_rad           = angles[4];
    Roll2_Motor.total_angle_rad           = angles[5];
    /* 第 7 个（夹爪）由 Clamp_Target_Get() 换算，见 test */
}

void world_arm_set_clamp(uint8_t joint_index_unused, float value)
{
    (void)joint_index_unused;
    Clamp_Pos_Delta = value;
}

void world_arm_set_dma_busy(int busy)
{
    s_tx_busy = busy;
}

const uint8_t *world_arm_last_tx(uint16_t *len)
{
    if (len != NULL) {
        *len = s_tx_len;
    }
    return s_tx_buf;
}

uint32_t world_arm_tx_count(void)
{
    return s_tx_count;
}

void world_arm_tick_advance(uint32_t ms)
{
    stub_tick_advance(ms);
}
