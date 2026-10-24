#ifndef __BSP_KEY_H
#define __BSP_KEY_H

#include "stdint.h"
#include "stdbool.h"

typedef enum
{
    KEY_ID_MODE,
    KEY_ID_MAX,
} Key_Id_t;

typedef enum
{
    KEY_EVENT_NONE,     // 无触发
    KEY_EVENT_PRESSED,  // 触发按下（单次触发，松开前不会重复触发）
    KEY_EVENT_RELEASED, // 触发松开
} Key_Event_t;

void BSP_Key_Init(void);
void BSP_Key_Scan(void);  // 必须放在固定周期的任务或定时器中断中（例如 10ms）
Key_Event_t BSP_Key_GetEvent(Key_Id_t id); // 上层获取事件
bool BSP_Key_IsPressed(Key_Id_t id);       // 获取当前物理状态（按下/松开）

#endif
