/**
 ******************************************************************************
 * @file    gimbal_test.c
 * @brief   Gimbal 云台：模式状态机 + 监控判定 + 控制任务 在环测试
 ******************************************************************************
 * @note    被测的是 APP 层五个真实文件：
 *            mode_manager.c   模式切换（遥控/键鼠/射击三套入口 + 断联保护）
 *            monitor.c        堵转、摩擦轮到速、回中到位等判定
 *            motor_config.c   PID 参数与绑定
 *            motor_data.h/.c  初始化数据、目标值生成、目标限幅、单发/反转流程
 *            motor_control.c  PID 计算与发帧
 *
 *          测试全部通过"摆场景 -> 推进控制周期 -> 断言状态"来验证，
 *          不碰 internal static 函数，改实现不会推翻测试，行为变了才会响。
 *
 *          为什么要测这些：
 *            · 断联保护失效 = 遥控器没电了云台还在按最后一帧动；
 *            · 单发门控写错 = 摩擦轮没转起来就供弹，弹丸卡在摩擦轮里；
 *            · 堵转反转流程错 = 一次卡弹要人工下场拧螺丝；
 *            · 自瞄 yaw 不做 ±π 缠绕 = 云台突然转一整圈打到自己人。
 *          这些在调试器里都"看起来正常"，全靠代码路径本身对。
 *
 *          CAN 帧由 rm-common/tests 里的假 RM_Bus_Send 录下来，
 *          所以还能顺带验证"模式 -> 电机使能 -> 帧内容"这条链。
 ******************************************************************************
 */
#include <string.h>

#include "mode_manager.h"
#include "monitor.h"
#include "motor_control.h"
#include "motor_config.h"
#include "motor_data.h"
#include "remote_data.h"
#include "communication.h"
#include "imu.h"
#include "bsp_usart.h"      /* Remote_Pack 的 extern 声明在这里 */
#include "crc_check.h"
#include "stub_hal.h"
#include "test.h"
#include "test_bus.h"
#include "world_gimbal.h"

/* DM4310 帧里扭矩码的中值（扭矩为 0 时），用来判断方向而不用关心具体量程 */
#define DM_TORQUE_CODE_ZERO 2047

static int16_t dm_torque_code(const uint8_t data[8])
{
    return (int16_t)((((uint16_t)data[6] & 0x0FU) << 8) | data[7]);
}

/** @brief 找一帧指定 ID 的数据，找不到返回 NULL */
static const test_bus_frame_t *find_frame(uint16_t id)
{
    for (unsigned i = 0U; i < test_bus_count(); i++) {
        if (test_bus_at(i)->id == id) {
            return test_bus_at(i);
        }
    }
    return NULL;
}

/** @brief 按"总线 + ID"找帧
 *  0x200 这个控制组号在两条总线上都出现过：can1 是摩擦轮，can2 是取头 2006。
 *  只按 ID 找会拿到先发的那一帧，改一下发帧顺序就静默测错对象。 */
static const test_bus_frame_t *find_frame_on(void *handle, uint16_t id)
{
    for (unsigned i = 0U; i < test_bus_count(); i++) {
        if (test_bus_at(i)->handle == handle && test_bus_at(i)->id == id) {
            return test_bus_at(i);
        }
    }
    return NULL;
}

/** @brief 数"总线 + ID"上的帧数，用来验证发送分频 */
static unsigned count_frames_on(void *handle, uint16_t id)
{
    unsigned n = 0U;

    for (unsigned i = 0U; i < test_bus_count(); i++) {
        if (test_bus_at(i)->handle == handle && test_bus_at(i)->id == id) {
            n++;
        }
    }
    return n;
}

/** @brief 从 0x140 的 8 字节位流里取第 idx 个 10 位补码角度 */
static int16_t arm_angle_unpack(const uint8_t data[8], unsigned idx)
{
    uint64_t bits = 0U;

    for (unsigned i = 0U; i < 8U; i++) {
        bits |= (uint64_t)data[i] << (8U * i);      /* 小端拼回 64 位 */
    }
    int16_t raw = (int16_t)((bits >> (ARM_ANGLE_TX_BITS * idx)) & ARM_ANGLE_TX_MASK);

    if (raw & 0x0200) {                             /* 10 位补码符号扩展 */
        raw = (int16_t)(raw - 0x0400);
    }
    return raw;
}

/** @brief 取摩擦轮电流帧的三路电流（槽位映射：2=左、3=中、4=右） */
static void friction_frame_slots(uint16_t canid, int16_t slots[3])
{
    const test_bus_frame_t *f = find_frame_on(&hcan1, canid);

    slots[0] = 0;
    slots[1] = 0;
    slots[2] = 0;
    if (f == NULL) {
        return;
    }
    slots[0] = (int16_t)(((uint16_t)f->data[2] << 8) | f->data[3]);   /* 左 */
    slots[1] = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);   /* 中 */
    slots[2] = (int16_t)(((uint16_t)f->data[6] << 8) | f->data[7]);   /* 右 */
}

/*==============================================================================
 * 一、模式切换
 *============================================================================*/

static void case_power_on_is_stop(void)
{
    /* 上电第一拍：遥控数据全 0（mode_selection = 0 = 左键）应当直接进停止模式，
       这是"零输入不等于随便动"的安全默认 */
    world_gimbal_reset();
    world_run(1);

    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);
    CHECK_INT(Shoot_Mode_Get(), STOP_FIRE_MODE);
    CHECK_INT(Switch_Var.Yaw_Motor, OFF);
    CHECK_INT(Switch_Var.Pitch_Motor, OFF);
    CHECK_INT(Switch_Var.Friction_Motor, OFF);
    CHECK_INT(Switch_Var.Dial_Motor, OFF);
}

static void case_remote_control_mapping(void)
{
    /* 遥控控制档（CNS 打到左边）：左键停，右键/扳机跟随，暂停键取头。
       右键和扳机在这一档是同义的——底盘拿右键去切抬升模式（在跟随模式下上台阶），
       云台则保持跟随，所以两条输入都归到 FOLLOW_MODE。
       本档不再有分离模式入口：分离留给射击档左键与键鼠 r 键。 */
    static const struct
    {
        uint8_t  selection;
        int      expect_mode;
    } k_cases[] = {
        { LEFT_BUTTON_PRESS,    STOP_MODE       },
        { PAUSE_BUTTON_PRESS,   TAKEHEAD_MODE   },
        { RIGHT_BUTTON_PRESS,   FOLLOW_MODE     },
        { TRIGGER_BUTTON_PRESS, FOLLOW_MODE     },
    };

    for (unsigned i = 0U; i < sizeof(k_cases) / sizeof(k_cases[0]); i++) {
        world_gimbal_reset();
        world_set_toggle(ST_LEFT);
        world_set_mode_button(k_cases[i].selection);
        world_run(1);

        CHECK_INT(Gimbal_Mode_Get(), k_cases[i].expect_mode);
        CHECK_INT(Control_Mode, REMOTE_CONTROL);
        /* 遥控档位下不允许开火 */
        CHECK_INT(Shoot_Mode_Get(), STOP_FIRE_MODE);
    }
}

static void case_shoot_control_mapping(void)
{
    /* 射击控制档（CNS 中间）：右键进自瞄并开单发，左键回分离并停火 */
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(RIGHT_BUTTON_PRESS);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), AUTO_AIM_ARMOR_MODE);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);
    CHECK_INT(Control_Mode, SHOOT_CONTROL);

    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(LEFT_BUTTON_PRESS);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), SEPARATION_MODE);
    CHECK_INT(Shoot_Mode_Get(), STOP_FIRE_MODE);

    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(PAUSE_BUTTON_PRESS);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);

    /* 扳机在射击档只影响拨盘，不动云台模式 */
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(TRIGGER_BUTTON_PRESS);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);
}

static void case_mouse_key_mapping(void)
{
    /* 键鼠档（CNS 右边）：先按 R 进分离，再按住右键进自瞄，松开要回到分离 */
    world_gimbal_reset();
    world_set_toggle(ST_RIGHT);
    world_set_key(KEY_PRESSED_OFFSET_R);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), SEPARATION_MODE);
    CHECK_INT(Control_Mode, MOUSEKEY_CONTROL);

    /* 按住右键 -> 自瞄，并记住进入前的模式 */
    world_set_key(0U);
    world_set_mouse(0U, 1U, 0U, 0, 0);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), AUTO_AIM_ARMOR_MODE);

    /* 松开右键 -> 回到进入自瞄前的分离模式 */
    world_set_mouse(0U, 0U, 0U, 0, 0);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), SEPARATION_MODE);

    /* F 键跟随、R 键分离、B 键停止 */
    world_set_key(KEY_PRESSED_OFFSET_F);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), FOLLOW_MODE);

    world_set_key(KEY_PRESSED_OFFSET_B);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);
}

static void case_takehead_mode_motor_switch(void)
{
    /* 取头模式：云台两轴要带电把头部对正，导轨/夹爪走 2006，
       发射电机构必须全关——取头的时候摩擦轮转起来就是事故。 */
    world_gimbal_reset();
    world_set_toggle(ST_LEFT);
    world_set_mode_button(PAUSE_BUTTON_PRESS);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), TAKEHEAD_MODE);
    CHECK_INT(Switch_Var.Yaw_Motor, ON);
    CHECK_INT(Switch_Var.Pitch_Motor, ON);
    CHECK_INT(Switch_Var.TakeHead_Motor, ON);
    CHECK_INT(Switch_Var.Friction_Motor, OFF);
    CHECK_INT(Switch_Var.Dial_Motor, OFF);

    /* 键鼠档 G 键也能进，并且要把发射模式一起压回停止 */
    world_gimbal_reset();
    world_set_toggle(ST_RIGHT);
    world_set_key(KEY_PRESSED_OFFSET_G);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), TAKEHEAD_MODE);
    CHECK_INT(Shoot_Mode_Get(), STOP_FIRE_MODE);
    CHECK_INT(Switch_Var.TakeHead_Motor, ON);

    /* 切走后取头电机必须失力，否则下一次上电导轨会自己走 */
    world_set_key(KEY_PRESSED_OFFSET_B);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);
    CHECK_INT(Switch_Var.TakeHead_Motor, OFF);
}

static void case_remote_timeout_forces_stop(void)
{
    /* 遥控断联是最重要的安全行为：超过 REMOTE_TIMEOUT_TIME 必须全停 */
    world_gimbal_reset();
    world_set_toggle(ST_LEFT);
    world_set_mode_button(TRIGGER_BUTTON_PRESS);   /* 进跟随 */
    world_set_trigger(1U);                          /* 顺手让它处于发射请求状态 */
    world_run(2);
    CHECK_INT(Gimbal_Mode_Get(), FOLLOW_MODE);

    /* 断流 400ms：还没到门限，保持原状 */
    world_remote_stop_rx(400U);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), FOLLOW_MODE);

    /* 断流 600ms：必须停机，且发射也一起停 */
    world_remote_stop_rx(600U);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), STOP_MODE);
    CHECK_INT(Shoot_Mode_Get(), STOP_FIRE_MODE);
    CHECK_INT(Switch_Var.Friction_Motor, OFF);
    CHECK_INT(Switch_Var.Dial_Motor, OFF);

    /* 数据恢复后能正常回到工作模式 */
    world_remote_frame();
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), FOLLOW_MODE);
}

/*==============================================================================
 * 二、发射流程（摩擦轮门控 / 单发 / 堵转反转）
 *
 *   进入单发的唯一入口是"射击档 + 扳机"（Shoot_Contorl_Set），
 *   遥控档（CNS 左）会强制停火，所以这些用例都用 ST_MID。
 *============================================================================*/

/** @brief 摆好"射击档 + 单发"，摩擦轮已开、可选的转速由 rpm 决定
 *
 *  流程刻意复刻现场的按键顺序：
 *    1) 拨到射击档，模式进单发；
 *    2) 空转 250ms 让"单发最小间隔"这个 static 计数器归零（跨用例残留清零）；
 *    3) 第一次按扳机只拉起摩擦轮（此刻转速为 0，不供弹）；
 *    4) 把两级转速喂到目标值，等 Monitor 判定到位。
 *  friction_ready = 0 表示摩擦轮转不起来；1 表示两级都到速。
 *  转速用宏而不是写死数字：改了默认弹速，用例自动跟着走。
 */
static void enter_single_fire_ready(int friction_ready)
{
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(TRIGGER_BUTTON_PRESS);    /* 射击档扳机 = 只切单发 */
    world_set_friction_speed(0.0f, 0.0f);

    world_run(1);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);
    world_run_ms(DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME + 50U);

    /* 第一次扳机：只开摩擦轮 */
    world_set_trigger(1U);
    world_run(1);
    world_set_trigger(0U);
    world_run(12);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 0);

    /* 两级都到速（Monitor 是 10ms 任务，要跑满几个控制周期才会被调用） */
    if (friction_ready != 0) {
        world_set_friction_speed(FRICTION_FIRST_SPEED_DEFAULT, FRICTION_SECOND_SPEED_DEFAULT);
    }
    world_run(12);
}

static void case_single_fire_gating(void)
{
    /* 摩擦轮转不起来时按扳机：只开摩擦轮，一发都不许出 */
    enter_single_fire_ready(0);

    CHECK_INT(Switch_Var.Friction, ON);
    CHECK_INT(Detection_Flag.Friction_Speed, 0);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 0);

    /* 只有第一级转起来、第二级还没到速：仍然不许供弹。
       这是 6 摩擦引入的新失效模式——只判一级就放行，弹丸会被夹在两级之间。 */
    world_set_friction_speed(FRICTION_FIRST_SPEED_DEFAULT, 0.0f);
    world_run(12);
    CHECK_INT(Detection_Flag.Friction_Speed, 0);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 0);

    /* 两级都到速后才放行 */
    world_set_friction_speed(FRICTION_FIRST_SPEED_DEFAULT, FRICTION_SECOND_SPEED_DEFAULT);
    world_run(12);
    CHECK_INT(Detection_Flag.Friction_Speed, 1);

    world_set_trigger(1U);
    world_run(1);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 1);
}

static void case_single_fire_interval(void)
{
    enter_single_fire_ready(1);
    CHECK_INT(Detection_Flag.Friction_Speed, 1);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 0);

    /* 一次扳机一发 */
    world_set_trigger(1U);
    world_run(1);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 1);
    CHECK_INT(Switch_Var.Dial_Remote, OFF);        /* 请求已被消费，必须松开再按 */

    /* 最小间隔内连按：不许多打 */
    world_set_trigger(0U);
    world_run(1);
    world_set_trigger(1U);
    world_run(1);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 1);

    /* 等过最小间隔（DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME）再按：可以再打一发 */
    world_set_trigger(0U);
    world_run_ms(DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME + 10U);
    world_set_trigger(1U);
    world_run(1);
    CHECK_INT(Shoot_Heat_Data.bullet_num, 2);
}

static void case_dial_stall_reverse(void)
{
    int32_t bullets_before;

    enter_single_fire_ready(1);
    world_set_trigger(1U);
    world_run(1);
    bullets_before = Shoot_Heat_Data.bullet_num;
    CHECK_INT(bullets_before, 1);

    /* 拨盘顶死：速度几乎为 0、扭矩很大。
       位置给到"目标之后两个弹位"，反转才有回退空间
       （反转的退出条件是拨盘退回不足一个弹位，位置贴住目标会立刻退出）。 */
    world_set_trigger(0U);
    world_set_dial_feedback(*Dial.target + 2.0f * DIAL_SINGLE_SHOOT_ADD_POS, 0.0f, 6.5f);

    world_run_ms(DIAL_STALL_TIME - 200U);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);      /* 还没到判定时间 */

    world_run_ms(400U);
    CHECK_INT(Shoot_Mode_Get(), REVERSE_MODE);          /* 进反转 */
    CHECK_INT(Shoot_Heat_Data.bullet_num, bullets_before - 2);  /* 反转要扣两发 */
    CHECK_INT(Detection_Flag.Dial_Stall, 1);

    /* 反转把拨盘退回到不足一个弹位后，自动回单发 */
    world_set_dial_feedback(*Dial.target + 0.5f * DIAL_SINGLE_SHOOT_ADD_POS, 0.5f, 0.5f);
    world_run(4);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);
    CHECK_INT(Detection_Flag.Dial_Stall, 0);
}

/*==============================================================================
 * 三、目标角处理（限位 / 自瞄缠绕）
 *============================================================================*/

static void case_pitch_limit(void)
{
    /* pitch 上下限是有效值（GIMBAL_PITCH_UP/DOWN_LIMIT_ANGLE），目标角必须被夹住；
       否则机械限位会被电机硬顶上，直接扫齿 */
    world_gimbal_reset();
    world_set_toggle(ST_LEFT);
    world_set_mode_button(RIGHT_BUTTON_PRESS);   /* 分离模式 */
    world_set_gimbal_feedback(0.0f, GIMBAL_PITCH_MIDDLE_ANGLE, 0.0f, 0.0f);
    world_run(2);

    Gimbal_Target_Angle.separation_pitch = 10.0f;      /* 远超上限 */
    world_run(1);
    CHECK(Gimbal_Target_Angle.separation_pitch <= GIMBAL_PITCH_DOWN_LIMIT_ANGLE + 1e-4f);
    CHECK(Gimbal_Target_Angle.separation_pitch >= GIMBAL_PITCH_UP_LIMIT_ANGLE - 1e-4f);

    Gimbal_Target_Angle.separation_pitch = -10.0f;     /* 远超下限 */
    world_run(1);
    CHECK(Gimbal_Target_Angle.separation_pitch <= GIMBAL_PITCH_DOWN_LIMIT_ANGLE + 1e-4f);
    CHECK(Gimbal_Target_Angle.separation_pitch >= GIMBAL_PITCH_UP_LIMIT_ANGLE - 1e-4f);
}

static void case_vision_yaw_wrap(void)
{
    /* 视觉给的角度只有 -π~π，自瞄目标却是连续角。
       如果直接把视觉角赋给目标，云台会在 ±π 处突然反向转一整圈。 */
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(RIGHT_BUTTON_PRESS);   /* 自瞄 */
    world_set_imu(0.0f, 0.0f, 0.0f, 0.0f);
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), AUTO_AIM_ARMOR_MODE);

    /* 视觉看到 +3.0 rad */
    world_set_vision(1U, 3.0f, 0.0f, 0U);
    world_run(1);
    float yaw_pos = Gimbal_Target_Angle.follow_yaw;
    CHECK_NEAR(yaw_pos, 3.0, 0.05);

    /* 目标转到 -3.0（同一侧继续往前转，视觉角越过 +π 后变成负值） */
    world_set_vision(1U, -3.0f, 0.0f, 0U);
    world_run(1);

    /* 正确行为：目标继续往前走到 3.28（= -3.0 + 2π），而不是跳回 -3.0 */
    CHECK_NEAR(Gimbal_Target_Angle.follow_yaw, 3.0 + (2.0 * 3.14159265358979 - 6.0), 0.05);
    CHECK(Gimbal_Target_Angle.follow_yaw > yaw_pos);
}

/*==============================================================================
 * 四、端到端：模式 -> 电机使能 -> CAN 帧
 *============================================================================*/

static void case_stop_mode_sends_zero_torque(void)
{
    /* 停止模式：仍然每周期发帧（保持电机在线），但控制量必须全是 0 */
    world_gimbal_reset();
    world_set_gimbal_feedback(0.0f, 0.0f, 0.0f, 0.0f);
    world_set_dial_feedback(0.0f, 0.0f, 0.0f);
    world_set_friction_speed(0.0f, 0.0f);
    world_run(1);

    test_bus_reset();
    world_run(1);

    /* yaw / pitch / dial 三帧力矩 + 两级摩擦轮各一帧电流 + 取头 2006 一帧 = 6 帧。
       取头帧在停止模式照样发（等于给 C610 一个零输出心跳），但四路电流必须全 0：
       取头开关关掉时电流是乘 0 出来的，不是靠上层"记得别调"。 */
    CHECK_INT(test_bus_count(), 6);
    CHECK_INT(test_bus_dropped(), 0);

    CHECK(find_frame(YAW_MOTOR_CANID) != NULL);
    CHECK(find_frame(PITCH_MOTOR_CANID) != NULL);
    CHECK(find_frame(DIAL_MOTOR_CANID) != NULL);
    CHECK(find_frame_on(&hcan1, FRICTION_FIRST_CANID) != NULL);
    CHECK(find_frame_on(&hcan1, FRICTION_SECOND_CANID) != NULL);

    /* 总线归属也要锁住：pitch 已从 CAN2 挪到 CAN1（和摩擦轮同一路），
       yaw / dial 仍在 CAN2。挂错总线在板上表现为"电机完全没反应"，
       帧本身还是照发的，所以只查"有帧"抓不到。 */
    CHECK(find_frame_on(&hcan1, PITCH_MOTOR_CANID) != NULL);
    CHECK(find_frame_on(&hcan2, YAW_MOTOR_CANID) != NULL);
    CHECK(find_frame_on(&hcan2, DIAL_MOTOR_CANID) != NULL);

    CHECK_INT(dm_torque_code(find_frame(YAW_MOTOR_CANID)->data), DM_TORQUE_CODE_ZERO);
    CHECK_INT(dm_torque_code(find_frame(PITCH_MOTOR_CANID)->data), DM_TORQUE_CODE_ZERO);
    CHECK_INT(dm_torque_code(find_frame(DIAL_MOTOR_CANID)->data), DM_TORQUE_CODE_ZERO);

    /* 两级摩擦轮电流帧：每帧的四个槽位都必须是 0 */
    {
        int16_t first[3];
        int16_t second[3];

        friction_frame_slots(FRICTION_FIRST_CANID, first);
        friction_frame_slots(FRICTION_SECOND_CANID, second);
        for (int i = 0; i < 3; i++) {
            CHECK_INT(first[i], 0);
            CHECK_INT(second[i], 0);
        }
        /* 槽位 1 恒为 0（保留给同组第 4 个电机） */
        CHECK_INT(find_frame_on(&hcan1, FRICTION_FIRST_CANID)->data[0], 0);
        CHECK_INT(find_frame_on(&hcan1, FRICTION_SECOND_CANID)->data[0], 0);
    }

    /* 取头 2006：can2 的 0x200 组帧，导轨/夹爪两路 + 预留两路全是 0。
       注意它和 can1 的摩擦轮帧同 ID，必须按句柄区分。 */
    {
        const test_bus_frame_t *takehead = find_frame_on(&hcan2, TAKEHEAD_MOTOR_CANID);

        CHECK(takehead != NULL);
        if (takehead != NULL) {
            for (int i = 0; i < 8; i++) {
                CHECK_INT(takehead->data[i], 0);
            }
        }
    }
}

static void case_separation_mode_drives_towards_target(void)
{
    /* 分离模式：编码器反馈与目标有偏差时，yaw/pitch 帧里必须有对应方向的扭矩。
       进分离的入口现在只剩两个：射击档（CNS 中间）按左键、键鼠档按 R。
       这里走射击档，因为它是纯遥控可达的那一条。 */
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(LEFT_BUTTON_PRESS);
    world_set_gimbal_feedback(0.0f, GIMBAL_PITCH_MIDDLE_ANGLE, 0.0f, 0.0f);
    world_run(2);
    CHECK_INT(Gimbal_Mode_Get(), SEPARATION_MODE);

    /* 正向偏差：目标比反馈大 */
    Gimbal_Target_Angle.separation_yaw = 0.2f;
    test_bus_reset();
    world_run(1);
    CHECK(dm_torque_code(find_frame(YAW_MOTOR_CANID)->data) != DM_TORQUE_CODE_ZERO);

    /* 反向偏差：扭矩方向必须反过来（符号写错就是"越推越远"） */
    int16_t code_positive = dm_torque_code(find_frame(YAW_MOTOR_CANID)->data);
    Gimbal_Target_Angle.separation_yaw = -0.2f;
    test_bus_reset();
    world_run(1);
    int16_t code_negative = dm_torque_code(find_frame(YAW_MOTOR_CANID)->data);

    CHECK(code_positive > DM_TORQUE_CODE_ZERO);
    CHECK(code_negative < DM_TORQUE_CODE_ZERO);
}

static void case_friction_and_dial_gating_in_frames(void)
{
    /* 自瞄 + 单发（此时电机全部使能），检查两级摩擦轮的 PID 输出真的落到了电流帧上。
       两级各占一帧：第一级 0x200、第二级 0x1FF；
       帧内槽位映射（宏 Gimbal_Friction_*_Current_Control(x,y,z) 的参数是 左/右/中）：
       槽位1 恒 0，槽位2=左、槽位3=中、槽位4=右。 */
    int16_t first[3];
    int16_t second[3];

    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(RIGHT_BUTTON_PRESS);   /* 自瞄 + 单发 */
    world_set_vision(0U, 0.0f, 0.0f, 1U);        /* 视觉给开火许可 */
    world_run(1);
    CHECK_INT(Gimbal_Mode_Get(), AUTO_AIM_ARMOR_MODE);
    CHECK_INT(Shoot_Mode_Get(), SINGLE_FIRE_MODE);

    /* 反馈为 0、目标为默认转速 -> 误差很大，两级都应打满 */
    world_set_friction_speed(0.0f, 0.0f);
    test_bus_reset();
    world_run(1);

    CHECK(find_frame(FRICTION_FIRST_CANID) != NULL);
    CHECK(find_frame(FRICTION_SECOND_CANID) != NULL);
    friction_frame_slots(FRICTION_FIRST_CANID, first);
    friction_frame_slots(FRICTION_SECOND_CANID, second);

    /* 每一级内部：左右反向（把弹丸夹住往前推），中间那路与右侧同向 */
    for (int stage = 0; stage < 2; stage++) {
        const int16_t *sl = (stage == 0) ? first : second;

        CHECK(sl[0] != 0);                       /* 左 */
        CHECK(sl[2] != 0);                       /* 右 */
        CHECK((sl[0] > 0) != (sl[2] > 0));       /* 左右方向相反 */
        CHECK((sl[1] > 0) == (sl[2] > 0));       /* 中间与右侧同向 */
    }

    /* 两级转速都到达各自目标后误差归零，电流应回到 0 附近。
       注意两个默认转速不同（4420 / 5000），必须按级喂，不能给同一个数。 */
    world_set_friction_speed(FRICTION_FIRST_SPEED_DEFAULT, FRICTION_SECOND_SPEED_DEFAULT);
    test_bus_reset();
    world_run(1);

    friction_frame_slots(FRICTION_FIRST_CANID, first);
    friction_frame_slots(FRICTION_SECOND_CANID, second);
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(first[i], 0.0, 200.0);
        CHECK_NEAR(second[i], 0.0, 200.0);
    }
}

static void case_target_follows_remote_sticks(void)
{
    /* 遥控摇杆推动目标角：正向推 -> 分离目标角变大；输入衰减到 0 后不再累加。
       摇杆增量落到哪个目标系取决于当前模式（跟随类走 follow_yaw，编码器类走
       separation_yaw），所以这里必须先停在分离模式再推杆。 */
    world_gimbal_reset();
    world_set_toggle(ST_MID);
    world_set_mode_button(LEFT_BUTTON_PRESS);
    world_set_gimbal_feedback(0.0f, GIMBAL_PITCH_MIDDLE_ANGLE, 0.0f, 0.0f);
    world_run(2);
    CHECK_INT(Gimbal_Mode_Get(), SEPARATION_MODE);

    float before = Gimbal_Target_Angle.separation_yaw;
    world_set_sticks(-1.0f, 0.0f);        /* ch0 负 = 一个方向 */
    world_run(10);
    float after = Gimbal_Target_Angle.separation_yaw;
    CHECK(fabsf(after - before) > 1e-4f);

    /* 输入衰减系数为 0（相当于遥控断流被冻结）时，目标必须停住 */
    world_set_input_scale(0.0f);
    float frozen = Gimbal_Target_Angle.separation_yaw;
    world_run(10);
    CHECK_NEAR(Gimbal_Target_Angle.separation_yaw, frozen, 1e-6);
}

/*==============================================================================
 * 五、通信层：视觉串口帧 / 板间广播帧
 *============================================================================*/

/** @brief 按固件里的格式组一帧视觉数据（含帧头、CRC16、帧尾） */
static void vision_frame_build(uint8_t frame[MINIPC_RX_LEN],
                               uint8_t state, int16_t yaw_mrad, int16_t pitch_mrad)
{
    uint16_t crc;

    memset(frame, 0, MINIPC_RX_LEN);
    frame[0] = MINIPC_FRAME_HEAD;
    frame[1] = state;
    frame[2] = (uint8_t)(yaw_mrad);          /* int16 小端 */
    frame[3] = (uint8_t)(yaw_mrad >> 8);
    frame[4] = (uint8_t)(pitch_mrad);
    frame[5] = (uint8_t)(pitch_mrad >> 8);
    frame[8] = 1U;                            /* fire_status */
    frame[9] = 0U;                            /* rotate_flag */

    crc = Get_CRC16_Check_Sum(frame, MINIPC_RX_CRC_LEN, MINIPC_CRC16_INIT);
    frame[MINIPC_RX_CRC_LEN]     = (uint8_t)(crc);        /* 低字节在前 */
    frame[MINIPC_RX_CRC_LEN + 1] = (uint8_t)(crc >> 8);
    frame[MINIPC_RX_LEN - 1]     = MINIPC_FRAME_TAIL;
}

static void case_vision_frame_crc(void)
{
    /* 视觉链路是"只靠 CRC 决定能不能用"的：帧头帧尾只管分帧。
       任何一条校验不过都必须整帧丢弃，不能把半帧数据写进 minipc_rx ——
       否则自瞄会按一个错的角度转过去。 */
    uint8_t frame[MINIPC_RX_LEN];

    world_gimbal_reset();

    /* 先放一个"上一帧有效值"做哨兵，验证失败路径不改动它 */
    minipc_rx.yaw_vision_angle   = 7.0f;
    minipc_rx.pitch_vision_angle = 7.0f;

    /* ---- 1) 长度不对 ---- */
    vision_frame_build(frame, 1U, 1000, 500);
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN - 1U), VISION_ERROR);

    /* ---- 2) 空指针 ---- */
    CHECK_INT(Gimbal_MiniPC_Data_Get(NULL, MINIPC_RX_LEN), VISION_ERROR);

    /* ---- 3) 帧头错 ---- */
    vision_frame_build(frame, 1U, 1000, 500);
    frame[0] = 0x55;
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_ERROR);

    /* ---- 4) 帧尾错 ---- */
    vision_frame_build(frame, 1U, 1000, 500);
    frame[MINIPC_RX_LEN - 1] = 0x00;
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_ERROR);

    /* ---- 5) 数据段被改一个 bit，CRC 必须抓到 ---- */
    vision_frame_build(frame, 1U, 1000, 500);
    frame[2] ^= 0x01U;
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_ERROR);

    /* ---- 6) CRC 两个字节顺序调换（视觉侧曾经踩过的坑）---- */
    vision_frame_build(frame, 1U, 1000, 500);
    CHECK(frame[MINIPC_RX_CRC_LEN] != frame[MINIPC_RX_CRC_LEN + 1]);   /* 否则调换等于没调 */
    {
        uint8_t tmp = frame[MINIPC_RX_CRC_LEN];
        frame[MINIPC_RX_CRC_LEN]     = frame[MINIPC_RX_CRC_LEN + 1];
        frame[MINIPC_RX_CRC_LEN + 1] = tmp;
        CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_ERROR);
    }

    /* 上面 6 次失败一次都不许碰 minipc_rx，也不许记成功 */
    CHECK_NEAR(minipc_rx.yaw_vision_angle, 7.0, 1e-6);
    CHECK_NEAR(minipc_rx.pitch_vision_angle, 7.0, 1e-6);
    CHECK_INT(Minipc_Rx_Ok_Cnt, 0);
    CHECK_INT(Minipc_Rx_Err_Cnt, 6);

    /* ---- 7) 正常帧：角度按 /1000 换成 rad，时间戳刷新 ---- */
    vision_frame_build(frame, 1U, 1000, -500);
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_OK);
    CHECK_NEAR(minipc_rx.yaw_vision_angle, 1.0, 1e-6);
    CHECK_NEAR(minipc_rx.pitch_vision_angle, -0.5, 1e-6);
    CHECK_INT(minipc_rx.state_flag, 1);
    CHECK_INT(minipc_rx.fire_status, 1);
    CHECK_INT(Minipc_Rx_Ok_Cnt, 1);
    CHECK_INT(Minipc_Rx_Err_Cnt, 6);
    CHECK(stub_tick_now() - Minipc_Rx_Time < 5U);

    /* ---- 8) 角度全 0 但 state_flag=1（视觉没识别到东西仍报 1）：
       电控侧必须自己把 state_flag 压成 0，否则自瞄会对着零点转 ---- */
    vision_frame_build(frame, 1U, 0, 0);
    CHECK_INT(Gimbal_MiniPC_Data_Get(frame, MINIPC_RX_LEN), VISION_OK);
    CHECK_INT(minipc_rx.state_flag, 0);
    CHECK_NEAR(minipc_rx.yaw_vision_angle, 0.0, 1e-6);
}

static void case_vision_tx_frame(void)
{
    /* 云台给视觉发的是"当前姿态 + 模式"。CRC 覆盖 frame_header..aim_status，
       而帧尾在 CRC 之后写 —— 顺序反了 CRC 就永远对不上，视觉会全丢帧。 */
    unsigned i;

    world_gimbal_reset();
    world_run(1);                            /* 让模式落定 */
    IMU.pitch = 0.5f;
    IMU.yaw   = -1.0f;

    /* world_run 里的 Motor_Control 也会调这个函数，分频相位已经不在 0，
       这里显式归零，下面的"第几次才发"才有确定答案 */
    Gimbal_Communication_Cnt_Reset();
    stub_uart_tx_reset();
    for (i = 0U; i < MINIPC_TX_DIV; i++) {   /* ÷4 分频：第 4 次才真发 */
        if (i < MINIPC_TX_DIV - 1U) {
            Gimbal_MiniPC_Data_Send();
            CHECK_INT(stub_uart_tx_len(), 0);
        } else {
            Gimbal_MiniPC_Data_Send();
        }
    }

    CHECK_INT(stub_uart_tx_len(), sizeof(minipc_tx));
    CHECK_INT(MINIPC_TX_LEN, sizeof(minipc_tx));       /* 结构体不许有填充 */
    CHECK_INT(minipc_tx.frame_header, MINIPC_TX_HEAD);
    CHECK_INT(minipc_tx.frame_tail, MINIPC_TX_TAIL);
    CHECK_INT(minipc_tx.crc16,
              Get_CRC16_Check_Sum((uint8_t *)&minipc_tx, MINIPC_TX_CRC_LEN, MINIPC_CRC16_INIT));

    /* pitch / yaw 各 1000 倍后拆成 16 位，高字节在前 */
    CHECK_INT((uint8_t)minipc_tx.cmd1, 0x01);          /* 500 >> 8 */
    CHECK_INT((uint8_t)minipc_tx.cmd2, 0xF4);          /* 500 & 0xFF */
    CHECK_INT((uint8_t)minipc_tx.cmd3, 0xFC);          /* -1000 >> 8，算术右移保留符号 */
    CHECK_INT((uint8_t)minipc_tx.cmd4, 0x18);          /* -1000 & 0xFF */
    CHECK_INT(minipc_tx.aim_status, 0);
}

static void case_broadcast_layout_and_div(void)
{
    /* 0x140 是机械臂唯一的输入源：字节错一个，对面就按错的值动。
       同时验证 ÷5 分频 —— 分频写在函数里而不是调用点，容易在改动中丢掉。
       0x110 遥控广播的逐字节布局也一并锁住：云台是底盘/机械臂的遥控数据源。 */
    const test_bus_frame_t *custom;
    const test_bus_frame_t *remote;
    unsigned i;

    world_gimbal_reset();
    IMU.temperate = 30.0f;                             /* IMU 正常，bit1 才能置起来 */
    world_set_key(KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_F);
    Remote_Pack.rc.ch2 = 0x1234;
    Remote_Pack.rc.ch3 = (int16_t)0xFEDC;              /* 负数，顺带验高字节补码 */
    world_set_toggle(2U);
    world_set_mode_button(RIGHT_BUTTON_PRESS);

    test_bus_reset();
    world_run(REMOTE_TX_DIV - 1U);
    /* 0x110 / 0x140 / 0x120 三条广播都还没到分频点 */
    CHECK_INT(count_frames_on(&hcan2, REMOTE_DATA_ID), 0);
    CHECK_INT(count_frames_on(&hcan2, CUSTOM_DATA_ID), 0);
    CHECK_INT(count_frames_on(&hcan2, UI_DATA_ID), 0);

    world_run(1);
    /* 三条广播各用各的计数器：共用一个会让 0x120 的计数跟着 0x110 乱。
       曾经就是把 ++Remote_Tx_Cnt 抄进 Gimbal_UI_Data_Send 而没改，CI 在这里响的。 */
    CHECK_INT(count_frames_on(&hcan2, REMOTE_DATA_ID), 1);
    CHECK_INT(count_frames_on(&hcan2, CUSTOM_DATA_ID), 1);
    CHECK_INT(count_frames_on(&hcan2, UI_DATA_ID), 1);

    /* 0x110 逐字节布局断言 */
    remote = find_frame_on(&hcan2, REMOTE_DATA_ID);
    CHECK(remote != NULL);
    if (remote != NULL) {
        CHECK_INT(remote->data[0], 0x02);
        CHECK_INT(remote->data[1], 0x01);
        CHECK_INT(remote->data[2], 0x12);
        CHECK_INT(remote->data[3], 0x34);
        CHECK_INT(remote->data[4], 0xFE);   /* ch3=0xFEDC(-292) 算术右移 8 位 */
        CHECK_INT(remote->data[5], 0xDC);   /* ch3 低字节 */
        CHECK_INT(remote->data[6], 0x21);
        CHECK_INT(remote->data[7],
                  GIMBAL_FLAG_REMOTE_ONLINE | GIMBAL_FLAG_IMU_OK |
                  GIMBAL_FLAG_VISION_ONLINE | GIMBAL_FLAG_VT13_ONLINE);
        CHECK_INT(remote->data[7] & GIMBAL_FLAG_RESERVED_MASK, 0);
    }

    /* ---- 分频：再跑一轮 5 个周期，再各发一帧 ---- */
    test_bus_reset();
    world_run(REMOTE_TX_DIV);
    CHECK_INT(count_frames_on(&hcan2, CUSTOM_DATA_ID), 1);
    CHECK_INT(count_frames_on(&hcan2, UI_DATA_ID), 1);

    /* 0x120 目前传全 0 占位（Gimbal_UI_Data_Send(0,0,0,0,0,0)），
       内容等调车再填，这里只锁"帧确实发出去了、ID 对"。 */
    CHECK(find_frame_on(&hcan2, UI_DATA_ID) != NULL);

    /* ---- 0x140 的 10bit × 6 打包 ---- */
    for (i = 0U; i < ARM_ANGLE_TX_NUM; i++) {
        Remote_Pack.arm_angle.angle[i] = 0.0f;
    }
    Remote_Pack.arm_angle.angle[0] =   0.0f;           /*   0 */
    Remote_Pack.arm_angle.angle[1] =   0.01f;          /*  +1 */
    Remote_Pack.arm_angle.angle[2] =  -0.01f;          /*  -1 */
    Remote_Pack.arm_angle.angle[3] =   1.0f;           /* +100 */
    Remote_Pack.arm_angle.angle[4] =  -1.0f;           /* -100 */
    Remote_Pack.arm_angle.angle[5] =   5.0f;           /* +500，接近正上限 */
    Remote_Pack.arm_angle.angle[ARM_ANGLE_NUM - 1U] = 9.0f;   /* 第 7 个是预留位，不许进帧 */

    test_bus_reset();
    world_run(CUSTOM_TX_DIV);

    custom = find_frame_on(&hcan2, CUSTOM_DATA_ID);
    CHECK(custom != NULL);
    if (custom != NULL) {
        CHECK_INT(arm_angle_unpack(custom->data, 0U), 0);
        CHECK_INT(arm_angle_unpack(custom->data, 1U), 1);
        CHECK_INT(arm_angle_unpack(custom->data, 2U), -1);
        CHECK_INT(arm_angle_unpack(custom->data, 3U), 100);
        CHECK_INT(arm_angle_unpack(custom->data, 4U), -100);
        CHECK_INT(arm_angle_unpack(custom->data, 5U), 500);
        /* bit[60..63] 保留，恒 0 */
        CHECK_INT(custom->data[7] >> 4, 0);
    }

    /* ---- 饱和：超过 +5.11rad 必须削到 511，不能溢出回负数 ---- */
    Remote_Pack.arm_angle.angle[0] = 6.0f;
    test_bus_reset();
    world_run(CUSTOM_TX_DIV);
    custom = find_frame_on(&hcan2, CUSTOM_DATA_ID);
    CHECK(custom != NULL);
    if (custom != NULL) {
        CHECK_INT(arm_angle_unpack(custom->data, 0U), ARM_ANGLE_TX_MAX);
    }
}

/** @brief 版本帧（0x150）：1Hz 分频 + 机读字节编排
 *  version.h 在 host 测试里由 tests/stub/version.h 提供固定值
 *  BUILD_VERSION="v0.1.1-3-gdc93531"、BUILD_GIT_SHA8="dc93531b"、干净构建。
 *  锁两点：分频 500 才发一帧（不是每周期狂发、也不是漏发）；8 字节编排正确，
 *  否则板间总线上的底盘/机械臂/上位机按错字段读版本号。 */
static void case_version_frame(void)
{
    const test_bus_frame_t *ver;

    world_gimbal_reset();
    test_bus_reset();

    /* 499 个周期还没到分频点，不该有任何 0x150 帧。
       注：test_bus 容量 64，推进 499 周期时电机控制帧早已溢出，
       但版本帧只在第 500 周期才发，这里只需在关键点前后清 bus 观察。 */
    world_run(VERSION_TX_DIV - 1U);
    test_bus_reset();                          /* 清掉前 499 周期的电机帧，只看最后 1 周期 */
    world_run(1U);
    CHECK_INT(count_frames_on(&hcan2, VERSION_DATA_ID), 1);   /* 第 500 周期恰好发一帧 */

    ver = find_frame_on(&hcan2, VERSION_DATA_ID);
    CHECK(ver != NULL);
    if (ver != NULL) {
        CHECK_INT(ver->data[0], 0);          /* major 0 */
        CHECK_INT(ver->data[1], 1);          /* minor 1 */
        CHECK_INT(ver->data[2], 1);          /* patch 1 */
        CHECK_INT(ver->data[3], 'd');        /* SHA8 前 4 字节 "dc93"（高位在前） */
        CHECK_INT(ver->data[4], 'c');
        CHECK_INT(ver->data[5], '9');
        CHECK_INT(ver->data[6], '3');
        CHECK_INT(ver->data[7], 0);          /* 干净构建，非 -dirty */
    }

    /* 再跑满一整轮，确认 1Hz 稳定、每 500 周期不多发 */
    test_bus_reset();
    world_run(VERSION_TX_DIV - 1U);
    test_bus_reset();
    world_run(1U);
    CHECK_INT(count_frames_on(&hcan2, VERSION_DATA_ID), 1);
}


/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("gimbal APP (模式状态机 / 发射流程 / 目标与发帧)");

    TEST_CASE("上电零输入停在停止模式")            { case_power_on_is_stop(); }
    TEST_CASE("遥控档：四键映射")                  { case_remote_control_mapping(); }
    TEST_CASE("射击档：右键进自瞄并开火")          { case_shoot_control_mapping(); }
    TEST_CASE("键鼠档：自瞄进出与快捷键")          { case_mouse_key_mapping(); }
    TEST_CASE("取头模式：电机使能与取头电机开关")  { case_takehead_mode_motor_switch(); }
    TEST_CASE("遥控断联强制停机")                  { case_remote_timeout_forces_stop(); }
    TEST_CASE("单发：摩擦轮未到速不供弹")          { case_single_fire_gating(); }
    TEST_CASE("单发：一次扳机一发 + 最小间隔")     { case_single_fire_interval(); }
    TEST_CASE("堵转 → 反转 → 扣弹 → 回单发")       { case_dial_stall_reverse(); }
    TEST_CASE("pitch 目标角限位")                  { case_pitch_limit(); }
    TEST_CASE("自瞄 yaw 跨 ±π 不缠绕")             { case_vision_yaw_wrap(); }
    TEST_CASE("停止模式下发零扭矩帧")              { case_stop_mode_sends_zero_torque(); }
    TEST_CASE("分离模式按偏差方向出扭矩")          { case_separation_mode_drives_towards_target(); }
    TEST_CASE("摩擦轮开关与 PID 输出落到帧上")     { case_friction_and_dial_gating_in_frames(); }
    TEST_CASE("摇杆推目标 + 输入衰减冻结")         { case_target_follows_remote_sticks(); }
    TEST_CASE("视觉帧：CRC 四类错误 + 逐字段解包")  { case_vision_frame_crc(); }
    TEST_CASE("视觉帧：上行 CRC 覆盖范围与字节序")  { case_vision_tx_frame(); }
    TEST_CASE("0x110/0x140 字节布局 + 发送分频")    { case_broadcast_layout_and_div(); }
    TEST_CASE("版本帧 0x150：1Hz 分频 + 机读字节")   { case_version_frame(); }

    return TEST_DONE();
}
