#ifndef __MODE_MANAGER_H__
#define __MODE_MANAGER_H__

#include <stdint.h>
#include <stdbool.h>

#define OFF 0
#define ON  1

typedef struct
{
    bool Wheel; // 轮子开关
    bool Rise;  // 抬升开关

    // 下面三个值同时决定抬升的运动方向
    int8_t F_Rise;// 前抬升开关
    int8_t M_Rise;// 中抬升开关
    int8_t R_Rise;// 后抬升开关

} Switch_Var_t;

typedef enum
{
    STOP_MODE,
    FOLLOW_MODE,
    SEPARATION_MODE,    // 分离模式必须限制在发射模式下才能用，且角度限幅需要限得非常小
    RISE_MODE,          // 抬升模式
    TAKEHEAD_MODE,      // 取头模式，这个模式下底盘只能左右平移

} Chassis_Mode_enum;

typedef enum    // 以后轮为参考，后轮在哪，当前车就第几级台阶，令当前在第n级台阶
{
    // 以下列枚举值作上四级台阶的流程图：0->1->2->3(完成第一级)->2->3(完成第二级)->2->3(完成第三级)->2->3->4(完成第四级且抬升恢复到初始位置)
    FR_PUSH,    // 前后抬升同时推，将车身抬高，上第一级时的第一步
    F_PULL,     // 前抬升拉，收起抬升，上第一级时的第二步（前轮搭上第一级台阶后就可以执行这一步）
    FM_PUSH,    // 前中抬升同时推，将车身抬高，上第一级时的第三步（当前抬升到达第n+2级台阶时就可以执行这一步，执行这一步时正在上第n级台阶，且此时后轮悬空）
    FM_PULL,    // 前中抬升拉，收起抬升，上第一级时的第四步（当后轮搭上第n级台阶时就可以执行这一步，执行这一步时已经上到第n级台阶）
    FR_PULL,    // 将前抬升和后抬升同时拉，收起抬升，这是上第四级台阶的最后一步
} Rise_Mode_enum;

typedef enum
{
    REMOTE_CONTROL,     // 遥控控制
    SHOOT_CONTROL,      // 发射控制
    MOUSEKEY_CONTROL,   // 键鼠控制

}Chassis_Control_Mode_enum;

extern Switch_Var_t Switch_Var;
extern Chassis_Control_Mode_enum Control_Mode;
extern Rise_Mode_enum Rise_State;

void Mode_Manager(void);
Chassis_Mode_enum Chassis_Mode_Get(void);

#endif
