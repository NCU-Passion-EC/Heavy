#ifndef __MODE_MANAGER_H__
#define __MODE_MANAGER_H__

#include <stdint.h>
#include <stdbool.h>

#define OFF 0
#define ON  1

typedef struct
{
    bool Wheel;
    bool Rise;

} Switch_Var_t;

typedef enum
{
    STOP_MODE,
    FOLLOW_MODE,
    SEPARATION_MODE,    // 分离模式必须限制在发射模式下才能用，且角度限幅需要限得非常小
    RISE_MODE,          // 抬升模式

} Chassis_Mode_enum;

extern Switch_Var_t Switch_Var;

void Mode_Manager(void);
Chassis_Mode_enum Chassis_Mode_Get(void);

#endif
