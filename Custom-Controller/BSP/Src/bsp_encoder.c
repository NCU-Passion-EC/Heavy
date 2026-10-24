#include "bsp_encoder.h"
#include "tim.h"  // STM32 HAL 生成的定时器头文件

static int32_t g_encoder_total = 0;    // 32位累计真实计数（绝不在这里做限幅）
static uint16_t g_encoder_last = 0;    // 上次16位原始值

void BSP_Encoder_Init(void)
{
    // 如果 CubeMX 已经启动了定时器，这里可以留空
    // 顺手同步一下当前硬件值，防止初始化瞬间产生错误增量
    g_encoder_last = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    g_encoder_total = 0;
}

void BSP_Encoder_Update(void)
{
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    // 经典的 16 位无符号相减转有符号处理，完美解决溢出问题
    int16_t delta = (int16_t)(current - g_encoder_last);

    if (delta != 0)
    {
        g_encoder_total += delta; // 只管老实累加，溢出变成 int32_t 级别
    }
    g_encoder_last = current;
}

int32_t BSP_Encoder_GetTotal(void)
{
    BSP_Encoder_Update(); // 调用时更新一次，保证数据是最新的
    return g_encoder_total;
}

int16_t BSP_Encoder_GetDelta(void)
{
    static int32_t last_total = 0;
    BSP_Encoder_Update();
    int16_t delta = (int16_t)(g_encoder_total - last_total);
    last_total = g_encoder_total;
    return delta;
}
