/**
 ******************************************************************************
 * @file    world_manipulator.c
 * @brief   Manipulator 测试的外部世界：遥控器全局量 + 任务推进
 ******************************************************************************
 * @note    Manipulator 的模式管理只依赖三样东西：
 *            Esp32_Pack   手柄数据（由 esp32_receive.c 里的解析器真实填充）
 *            Remote_Pack  图传遥控器数据（这里给定义，用不到就保持全 0）
 *            Mode / Motor_State  （在 mode_manager.c 内部）
 *          所以本文件很薄：给个 Remote_Pack，再把任务按周期跑起来。
 ******************************************************************************
 */
#include <string.h>

#include "hal_compat.h"
#include "stub_hal.h"
#include "bsp_usart.h"
#include "esp32_receive.h"
#include "mode_manager.h"
#include "world_manipulator.h"

Remote_Pack_t     Remote_Pack;
volatile uint32_t Remote_Update_Time;
volatile uint32_t Remote_Rx_Err_Cnt;

static uint32_t s_tick_base;

void world_manipulator_reset(void)
{
    memset(&Remote_Pack, 0, sizeof(Remote_Pack));
    memset(&Esp32_Pack, 0, sizeof(Esp32_Pack));

    stub_tick_set(1000U);
    s_tick_base = stub_tick_now();
    Remote_Update_Time = stub_tick_now();
    world_manipulator_drain();
}

void world_manipulator_drain(void)
{
    /* 解析器里的静态计数器跨用例累计，清零以便断言"这一批解出几帧" */
    Esp32_Rx_Frame_Cnt = 0U;
    Esp32_Rx_Err_Cnt   = 0U;
}

void world_manipulator_feed(const uint8_t *buf, uint16_t len)
{
    /* 真实固件在串口空闲中断里干的就是这一句 */
    (void)Esp32_Conversion(buf, len, &Esp32_Pack);
}

void world_manipulator_run(unsigned cycles)
{
    for (unsigned i = 0U; i < cycles; i++) {
        stub_tick_advance(2U);
        Mode_Manager();
    }
}

void world_manipulator_run_ms(uint32_t ms)
{
    world_manipulator_run(ms / 2U);
}

uint32_t world_manipulator_tick(void)
{
    return stub_tick_now() - s_tick_base;
}
