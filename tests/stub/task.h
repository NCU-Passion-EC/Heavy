/* FreeRTOS task.h 的替身：只声明 APP_Tasks.c 里用到的接口（本测试不链接它）。 */
#ifndef HEAVY_TEST_TASK_H
#define HEAVY_TEST_TASK_H

#include "FreeRTOS.h"

TickType_t xTaskGetTickCount(void);
void       vTaskDelayUntil(TickType_t *previousWakeTime, TickType_t increment);

#endif
