/**
 ******************************************************************************
 * @file    chassis_test.c
 * @brief   Chassis 底盘：模式状态机 + 麦轮速度解算 在环测试
 ******************************************************************************
 * @note    被测的是 APP 层四个真实文件：
 *            mode_manager.c   三档控制 + 五模式状态机 + 断联保护 + 电机开关 + 抬升方向状态机
 *            motor_config.c   电机实例 + PID 参数
 *            motor_data.c     麦轮速度解算、目标值生成、抬升堵转锁存
 *            motor_control.c  PID 计算 + 发帧
 *
 *          测试全部通过"摆场景 -> 推进控制周期 -> 断言状态/目标值"来验证。
 *
 *          重点覆盖两个已修的历史缺陷：
 *            1. Chassis_Vector_To_Mecanum_Wheel_Speed 曾把 RR/LR 写成 target_pos、
 *               Motor_PID_Calc 曾把 RF/LR 读成 target_pos —— 两个错位凑在一起
 *               "碰巧能跑"，但 RR/LR 的速度指令恒为 0，斜向/旋转运动失效。
 *               现在四轮统一走 target_spe，这里直接断言四轮目标值。
 *            2. mode_manager.c 的 Mode_Set 里 case RISE_MODE 曾缺 break
 *               （fallthrough 到 default，当前虽无害但属隐患），已补。
 *
 *          底盘没有 monitor，抬升堵转判定在 motor_data.c 中，由本套件覆盖；
 *          通信层 0x110/0x120/0x130 的字节布局已由 rm-common 与 arm_link_test 覆盖。
 ******************************************************************************
 */
#include <string.h>

#include "mode_manager.h"
#include "motor_config.h"
#include "motor_control.h"
#include "motor_data.h"
#include "remote_data.h"
#include "bsp_usart.h"
#include "communication.h"
#include "stub_hal.h"
#include "test.h"
#include "test_bus.h"
#include "world_chassis.h"

/* 麦轮解算（左手系，底盘正对方向是 y）的期望公式，与 motor_config.c 逐项对照 */
static void expect_mecanum(float vx, float vy, float wz,
                           float *lf, float *rf, float *rr, float *lr)
{
    *lf = -vx - vy - wz;
    *rf = -vx + vy - wz;
    *rr =  vx + vy - wz;
    *lr =  vx - vy - wz;
}

/*==============================================================================
 * 用例
 *============================================================================*/

/* 上电零输入：停在 STOP，四个轮子 + 抬升都不使能 */
static void case_power_on_is_stop(void)
{
    world_chassis_reset();
    world_run_mode(1U);

    CHECK_INT(Chassis_Mode_Get(), STOP_MODE);
    CHECK_INT(Switch_Var.Wheel, OFF);
    CHECK_INT(Switch_Var.Rise, OFF);
}

/* 遥控档（ST_LEFT）：四个模式按钮 → 模式映射 */
static void case_remote_control_mapping(void)
{
    static const struct { uint8_t btn; Chassis_Mode_enum want; } k[] = {
        { LEFT_BUTTON_PRESS,    STOP_MODE     },
        { RIGHT_BUTTON_PRESS,   RISE_MODE     },
        { TRIGGER_BUTTON_PRESS, FOLLOW_MODE   },
        { PAUSE_BUTTON_PRESS,   TAKEHEAD_MODE },
    };

    for (unsigned i = 0U; i < sizeof(k) / sizeof(k[0]); i++) {
        world_chassis_reset();
        world_set_toggle(ST_LEFT);
        world_set_mode_button(k[i].btn);
        world_run_mode(1U);

        CHECK_INT(Control_Mode, REMOTE_CONTROL);
        CHECK_INT(Chassis_Mode_Get(), k[i].want);
    }
}

/* 键鼠档（ST_RIGHT）：按键 → 模式映射（与云台同键位语义） */
static void case_mouse_key_mapping(void)
{
    static const struct { uint16_t key; Chassis_Mode_enum want; } k[] = {
        { KEY_PRESSED_OFFSET_F, FOLLOW_MODE     },
        { KEY_PRESSED_OFFSET_R, SEPARATION_MODE },
        { KEY_PRESSED_OFFSET_B, STOP_MODE       },
        { KEY_PRESSED_OFFSET_G, TAKEHEAD_MODE   },
        { KEY_PRESSED_OFFSET_C, RISE_MODE       },
    };

    for (unsigned i = 0U; i < sizeof(k) / sizeof(k[0]); i++) {
        world_chassis_reset();
        world_set_toggle(ST_RIGHT);
        world_set_key(k[i].key);
        world_run_mode(1U);

        CHECK_INT(Control_Mode, MOUSEKEY_CONTROL);
        CHECK_INT(Chassis_Mode_Get(), k[i].want);
    }
}

/* 射击档（ST_MID）：底盘保持 STOP，防止发射调试时误动 */
static void case_shoot_control_holds_stop(void)
{
    world_chassis_reset();
    world_set_toggle(ST_MID);
    world_run_mode(1U);

    CHECK_INT(Control_Mode, SHOOT_CONTROL);
    CHECK_INT(Chassis_Mode_Get(), STOP_MODE);
}

/* 各模式的电机使能开关（Wheel / Rise） */
static void case_mode_motor_switch(void)
{
    static const struct { Chassis_Mode_enum mode; int wheel; int rise; } k[] = {
        { STOP_MODE,       OFF, OFF },
        { FOLLOW_MODE,     ON,  OFF },
        { SEPARATION_MODE, ON,  OFF },
        { TAKEHEAD_MODE,   ON,  OFF },
        { RISE_MODE,       ON,  ON  },   /* 抬升模式：轮子 + 抬升都使能 */
    };

    for (unsigned i = 0U; i < sizeof(k) / sizeof(k[0]); i++) {
        world_chassis_reset();
        world_set_toggle(ST_RIGHT);   /* 键鼠档，用按键进对应模式 */
        switch (k[i].mode) {
            case STOP_MODE:       world_set_key(KEY_PRESSED_OFFSET_B); break;
            case FOLLOW_MODE:     world_set_key(KEY_PRESSED_OFFSET_F); break;
            case SEPARATION_MODE: world_set_key(KEY_PRESSED_OFFSET_R); break;
            case TAKEHEAD_MODE:   world_set_key(KEY_PRESSED_OFFSET_G); break;
            case RISE_MODE:       world_set_key(KEY_PRESSED_OFFSET_C); break;
            default: break;
        }
        world_run_mode(1U);

        CHECK_INT(Chassis_Mode_Get(), k[i].mode);
        CHECK_INT(Switch_Var.Wheel, k[i].wheel);
        CHECK_INT(Switch_Var.Rise,  k[i].rise);
    }
}

/* 遥控断联 500ms：强制停机，四轮 + 抬升都不使能 */
static void case_remote_timeout_forces_stop(void)
{
    world_chassis_reset();
    world_set_toggle(ST_RIGHT);
    world_set_key(KEY_PRESSED_OFFSET_F);   /* 先进 FOLLOW */
    world_run_mode(1U);
    CHECK_INT(Chassis_Mode_Get(), FOLLOW_MODE);

    /* 遥控静默 501ms（超过 REMOTE_TIMEOUT_TIME=500） */
    world_remote_stop_rx(501U);
    world_run_mode(1U);

    CHECK_INT(Chassis_Mode_Get(), STOP_MODE);
    CHECK_INT(Switch_Var.Wheel, OFF);
    CHECK_INT(Switch_Var.Rise,  OFF);
}

/* 麦轮速度解算：四轮目标都写 target_spe（修复的字段错位 bug）
 * 遥控档 FOLLOW 模式下，摇杆 std_ch2/std_ch3 驱动 Vx/Vy，验证四轮 target_spe
 * 按同一套公式联动，且 RR/LR 不再恒为 0（修复前误写 target_pos）。
 * 同时回归：摇杆回中（std=0）时目标为 0，底盘不会自己跑（曾误用 ch2 原始值）。 */
static void case_mecanum_writes_target_spe(void)
{
    world_chassis_reset();

    /* 先清零 static（STOP 模式下走 else 分支 Vx=Vy=Wz=0） */
    world_run_control(1U);

    /* 遥控档 + FOLLOW：std_ch2 前推满，std_ch3 回中 */
    world_set_toggle(ST_LEFT);
    world_set_mode_button(TRIGGER_BUTTON_PRESS);   /* FOLLOW */
    world_run_mode(1U);
    CHECK_INT(Chassis_Mode_Get(), FOLLOW_MODE);

    /* 摇杆前推满：std_ch2=1.0 -> Vx=1.0*5000*1.0=5000，std_ch3=0 -> Vy=0，Wz=0 */
    Remote_Pack.rc.std_ch2 = 1.0f;
    Remote_Pack.rc.std_ch3 = 0.0f;
    world_run_control(1U);

    float vx = 1.0f * 5000.0f * 1.0f;
    float vy = 0.0f;
    float lf, rf, rr, lr;
    expect_mecanum(vx, vy, 0.0f, &lf, &rf, &rr, &lr);

    CHECK_NEAR(LF_Wheel.target_spe, lf, 1e-2f);
    CHECK_NEAR(RF_Wheel.target_spe, rf, 1e-2f);
    CHECK_NEAR(RR_Wheel.target_spe, rr, 1e-2f);
    CHECK_NEAR(LR_Wheel.target_spe, lr, 1e-2f);

    /* 关键回归断言：RR/LR 的目标 = +vx（不再恒为 0） */
    CHECK(RR_Wheel.target_spe > 0.0f);
    CHECK(LR_Wheel.target_spe > 0.0f);
    CHECK_NEAR(RR_Wheel.target_spe, LR_Wheel.target_spe, 1e-2f);

    /* 摇杆回中：std 全 0，四轮目标归零（曾误用 ch2 原始值导致回中仍前进） */
    Remote_Pack.rc.std_ch2 = 0.0f;
    Remote_Pack.rc.std_ch3 = 0.0f;
    world_run_control(1U);
    CHECK_NEAR(LF_Wheel.target_spe, 0.0f, 1e-3f);
    CHECK_NEAR(RF_Wheel.target_spe, 0.0f, 1e-3f);
    CHECK_NEAR(RR_Wheel.target_spe, 0.0f, 1e-3f);
    CHECK_NEAR(LR_Wheel.target_spe, 0.0f, 1e-3f);
}

/* 键鼠档 FOLLOW 下的 ramp 累加：W 键让 Vy 正向累加，
 * 验证四轮 target_spe 跟随 Vy 累加（而非恒 0） */
static void case_mecanum_keyboard_ramp(void)
{
    world_chassis_reset();

    /* 先清零 static（STOP 模式下走 else 分支） */
    world_run_control(1U);

    world_set_toggle(ST_RIGHT);
    world_set_key(KEY_PRESSED_OFFSET_F);   /* FOLLOW */
    world_run_mode(1U);
    CHECK_INT(Chassis_Mode_Get(), FOLLOW_MODE);

    /* 按住 W（前进），跑 3 个控制周期，Vy 应累加到 300 */
    world_set_key(KEY_PRESSED_OFFSET_F | KEY_PRESSED_OFFSET_W);
    world_run_control(3U);

    float vy = 300.0f;   /* 3 个周期 × 100/周期 */
    float lf, rf, rr, lr;
    expect_mecanum(0.0f, vy, 0.0f, &lf, &rf, &rr, &lr);

    CHECK_NEAR(LF_Wheel.target_spe, lf, 1e-2f);
    CHECK_NEAR(RF_Wheel.target_spe, rf, 1e-2f);
    CHECK_NEAR(RR_Wheel.target_spe, rr, 1e-2f);
    CHECK_NEAR(LR_Wheel.target_spe, lr, 1e-2f);

    /* RR/LR 目标随 Vy 变化，不再是 0 */
    CHECK(RR_Wheel.target_spe != 0.0f);
    CHECK(LR_Wheel.target_spe != 0.0f);
}

/* 抬升模式：RISE_MODE 下 Wheel 和 Rise 都使能（缺 break 修复后的回归） */
static void case_rise_mode_enables_both(void)
{
    world_chassis_reset();
    world_set_toggle(ST_RIGHT);
    world_set_key(KEY_PRESSED_OFFSET_C);   /* RISE */
    world_run_mode(1U);

    CHECK_INT(Chassis_Mode_Get(), RISE_MODE);
    CHECK_INT(Switch_Var.Wheel, ON);
    CHECK_INT(Switch_Var.Rise,  ON);

    /* 切回 STOP 后 Rise 应关闭（确保 RISE 的 switch 不是被 fallthrough 污染） */
    world_set_key(KEY_PRESSED_OFFSET_B);
    world_run_mode(1U);
    CHECK_INT(Chassis_Mode_Get(), STOP_MODE);
    CHECK_INT(Switch_Var.Wheel, OFF);
    CHECK_INT(Switch_Var.Rise,  OFF);
}

/* 抬升方向表：切入 RISE_MODE 重置为 FR_PUSH，各状态驱动五台电机的方向与目标速度 */
static void case_rise_direction_table(void)
{
    const float speed = RISE_MOTOR_SPEED_DEFAULT;
    static const struct {
        Rise_Mode_enum state;
        int f, m, r;
    } k[] = {
        { FR_PUSH, -ON, OFF, -ON },
        { F_PULL,   ON, OFF,  OFF },
        { FM_PUSH, -ON, -ON,  OFF },
        { FM_PULL,  ON,  ON,  OFF },
        { FR_PULL,  ON, OFF,   ON },
    };

    world_chassis_reset();
    world_run_mode(1U);   /* 收敛到 STOP_MODE */

    world_set_toggle(ST_LEFT);
    world_set_mode_button(RIGHT_BUTTON_PRESS);   /* RISE_MODE */
    world_run_ms(2U);
    CHECK_INT(Rise_State, FR_PUSH);

    for (unsigned i = 0U; i < sizeof(k) / sizeof(k[0]); i++) {
        Rise_State = k[i].state;
        world_run_ms(2U);

        CHECK_INT(Switch_Var.F_Rise, k[i].f);
        CHECK_INT(Switch_Var.M_Rise, k[i].m);
        CHECK_INT(Switch_Var.R_Rise, k[i].r);
        CHECK_NEAR(F_Rise.target_spe,  speed * k[i].f, 1e-2f);
        CHECK_NEAR(RM_Rise.target_spe, speed * k[i].m, 1e-2f);
        CHECK_NEAR(LM_Rise.target_spe, speed * k[i].m, 1e-2f);
        CHECK_NEAR(RR_Rise.target_spe, speed * k[i].r, 1e-2f);
        CHECK_NEAR(LR_Rise.target_spe, speed * k[i].r, 1e-2f);
    }

    /* 退出 RISE_MODE：方向量与五台目标全部归零 */
    world_set_mode_button(LEFT_BUTTON_PRESS);   /* STOP_MODE */
    world_run_ms(2U);
    CHECK_INT(Switch_Var.Rise, OFF);
    CHECK_INT(Switch_Var.F_Rise, OFF);
    CHECK_INT(Switch_Var.M_Rise, OFF);
    CHECK_INT(Switch_Var.R_Rise, OFF);
    CHECK_NEAR(F_Rise.target_spe,  0.0f, 1e-2f);
    CHECK_NEAR(RM_Rise.target_spe, 0.0f, 1e-2f);
    CHECK_NEAR(LM_Rise.target_spe, 0.0f, 1e-2f);
    CHECK_NEAR(RR_Rise.target_spe, 0.0f, 1e-2f);
    CHECK_NEAR(LR_Rise.target_spe, 0.0f, 1e-2f);
}

/* 抬升堵转锁存：连续 5 拍确认、锁存后不随扭矩回落解除、状态切换释放 */
static void case_rise_stall_latch(void)
{
    world_chassis_reset();
    world_run_mode(1U);
    world_set_toggle(ST_LEFT);
    world_set_mode_button(RIGHT_BUTTON_PRESS);
    world_run_ms(2U);
    CHECK_NEAR(F_Rise.target_spe, -RISE_MOTOR_SPEED_DEFAULT, 1e-2f);

    /* 前抬升顶死：低速 + 高扭矩 */
    F_Rise_Motor.output_speed_rad = 0.0f;
    F_Rise_Motor.output_torque    = 3.0f;
    world_run_control(4U);
    CHECK_INT(F_Rise.stall_cnt, 4);
    CHECK_INT(F_Rise.stall, 0);
    CHECK_NEAR(F_Rise.target_spe, -RISE_MOTOR_SPEED_DEFAULT, 1e-2f);

    world_run_control(1U);   /* 第 5 拍确认并锁存 */
    CHECK_INT(F_Rise.stall, 1);
    CHECK_NEAR(F_Rise.target_spe, 0.0f, 1e-2f);
    CHECK_NEAR(RR_Rise.target_spe, -RISE_MOTOR_SPEED_DEFAULT, 1e-2f);

    /* 扭矩回落仍保持锁存，不再反复顶松 */
    F_Rise_Motor.output_torque = 0.0f;
    world_run_control(5U);
    CHECK_INT(F_Rise.stall, 1);
    CHECK_NEAR(F_Rise.target_spe, 0.0f, 1e-2f);

    /* 切换抬升状态释放锁存，下一步重新发力 */
    Rise_State = F_PULL;
    world_run_ms(2U);
    CHECK_INT(F_Rise.stall, 0);
    CHECK_INT(F_Rise.stall_cnt, 0);
    CHECK_NEAR(F_Rise.target_spe, RISE_MOTOR_SPEED_DEFAULT, 1e-2f);
}

/* 重新进入 RISE_MODE：Rise_State 重置为 FR_PUSH，堵转锁存也清零 */
static void case_rise_reentry_resets_state_and_latch(void)
{
    world_chassis_reset();
    world_run_mode(1U);
    world_set_toggle(ST_LEFT);
    world_set_mode_button(RIGHT_BUTTON_PRESS);
    world_run_ms(2U);

    F_Rise_Motor.output_speed_rad = 0.0f;
    F_Rise_Motor.output_torque    = 3.0f;
    world_run_control(5U);
    CHECK_INT(F_Rise.stall, 1);

    /* 退出到 STOP */
    world_set_mode_button(LEFT_BUTTON_PRESS);
    world_run_ms(2U);
    CHECK_INT(Switch_Var.Rise, OFF);
    CHECK_INT(F_Rise.stall, 0);
    CHECK_NEAR(F_Rise.target_spe, 0.0f, 1e-2f);

    /* 停着的时候即使 Rise_State 被改成别的状态，再进抬升也应从 FR_PUSH 开始 */
    F_Rise_Motor.output_torque = 0.0f;
    Rise_State = FM_PULL;
    world_set_mode_button(RIGHT_BUTTON_PRESS);
    world_run_ms(2U);
    CHECK_INT(Rise_State, FR_PUSH);
    CHECK_INT(F_Rise.stall, 0);
    CHECK_NEAR(F_Rise.target_spe, -RISE_MOTOR_SPEED_DEFAULT, 1e-2f);
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("chassis APP (模式状态机 / 麦轮速度解算)");

    TEST_CASE("上电零输入停在停止模式")              { case_power_on_is_stop(); }
    TEST_CASE("遥控档：四键映射")                    { case_remote_control_mapping(); }
    TEST_CASE("键鼠档：按键映射")                    { case_mouse_key_mapping(); }
    TEST_CASE("射击档：底盘保持停止")                { case_shoot_control_holds_stop(); }
    TEST_CASE("各模式电机使能开关")                  { case_mode_motor_switch(); }
    TEST_CASE("遥控断联 500ms 强制停机")             { case_remote_timeout_forces_stop(); }
    TEST_CASE("麦轮解算写 target_spe（回归）")       { case_mecanum_writes_target_spe(); }
    TEST_CASE("键鼠 ramp 累加驱动四轮目标")          { case_mecanum_keyboard_ramp(); }
    TEST_CASE("抬升模式双使能 + 缺 break 回归")      { case_rise_mode_enables_both(); }
    TEST_CASE("抬升方向表与五电机目标速度")          { case_rise_direction_table(); }
    TEST_CASE("抬升堵转锁存与状态切换释放")          { case_rise_stall_latch(); }
    TEST_CASE("重入抬升模式重置状态与锁存")          { case_rise_reentry_resets_state_and_latch(); }

    return TEST_DONE();
}
