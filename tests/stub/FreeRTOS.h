/* FreeRTOS 的替身：APP/Inc/APP_Tasks.h 只用到 TickType_t。
 * 真正的任务调度在主机上不存在，测试用 run_cycles() 手动推进。 */
#ifndef HEAVY_TEST_FREERTOS_H
#define HEAVY_TEST_FREERTOS_H

#include <stdint.h>

typedef uint32_t TickType_t;
typedef uint32_t BaseType_t;

#ifndef pdMS_TO_TICKS
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#endif

#endif
