#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <stdbool.h>

#define ON  1
#define OFF 0

typedef struct
{
    bool Yaw;
    bool Pitch1;
    bool Pitch2;
    bool Pitch3;
    bool Roll1;
    bool Roll2;
    bool Clamp;
}Motor_State_t;

typedef enum
{
    STOP_MODE,      // 停止模式
    CUSTOM_MODE,    // 自定义控制器模式
    HANDLE_MODE,    // 手柄模式
} Mode_enum;

typedef enum
{
    REMOTE_CONTROL,
    MOUSEKEY_CONTROL,
} Control_Mode_enum;

extern Motor_State_t Motor_State;
extern Control_Mode_enum Control_Mode;

/* 模式任务每个周期调用一次：读手柄按键、切模式、更新电机开关 */
void Mode_Manager(void);
Mode_enum Mode_Get(void);

#endif 
