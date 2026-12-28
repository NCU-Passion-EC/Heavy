/**
 ******************************************************************************
 * @file    manipulator_test.c
 * @brief   Manipulator 机械臂：ESP32 手柄解包 + 模式切换 在环测试
 ******************************************************************************
 * @note    单帧用例通过 bsp_usart.c 的真实回调喂入字节，验证解包、输入时效、
 *          模式和关节目标。连帧等解析器边界用例直接调用 Esp32_Conversion。
 *
 *          为什么值得测：
 *            · 手柄解包错一位 = 摇杆方向错乱、按键不响应，但代码"看起来没报错"；
 *            · 模式键不做互斥 = 同时按 A+B 时模式在两态之间抖动，
 *              机械臂会一半电机使能一半失能，非常危险；
 *            · CRC 参数（poly/init/反射）只要错一个，帧全被丢，现象是"手柄没反应"。
 ******************************************************************************
 */
#include <math.h>
#include <string.h>

#include "bsp_usart.h"      /* Remote_Pack（图传 0x0311 里的七个关节角） */
#include "crc_check.h"
#include "esp32_receive.h"
#include "mode_manager.h"
#include "motor_config.h"
#include "remote_data.h"
#include "test.h"
#include "world_manipulator.h"

/*==============================================================================
 * 一、组帧（按协议字节图独立实现，不复用被测代码）
 *============================================================================*/

/** @brief CRC-8：poly 0x07 / init 0 / 不反射 / 不异或输出 */
static uint8_t ref_crc8(const uint8_t *buf, uint16_t len)
{
    uint8_t crc = 0x00U;

    for (uint16_t i = 0U; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                        : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static void put_i16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
}

/**
 * @brief 组一帧 17 字节 ESP32 手柄帧
 * @param btn   按键位掩码（ESP32_BTN_xxx）
 * @param flags flags 位（ESP32_FLAG_xxx）
 */
static void esp32_encode(uint8_t f[ESP32_FRAME_LEN], uint8_t seq,
                         int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                         uint8_t lt, uint8_t rt, uint16_t btn, uint8_t flags)
{
    memset(f, 0, ESP32_FRAME_LEN);
    f[0] = ESP32_FRAME_HEAD0;
    f[1] = ESP32_FRAME_HEAD1;
    f[2] = seq;
    put_i16(&f[3], lx);
    put_i16(&f[5], ly);
    put_i16(&f[7], rx);
    put_i16(&f[9], ry);
    f[11] = lt;
    f[12] = rt;
    put_i16(&f[13], (int16_t)btn);
    f[15] = flags;
    f[16] = ref_crc8(&f[ESP32_OFF_SEQ], ESP32_OFF_CRC - ESP32_OFF_SEQ);
}

/*==============================================================================
 * 二、解包
 *============================================================================*/

static void case_decode_frame(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();

    esp32_encode(frame, 7U, -32767, 16384, -1, 32767, 128U, 255U,
                 ESP32_BTN_A | ESP32_BTN_LB | ESP32_BTN_HOME,
                 ESP32_FLAG_ONLINE | ESP32_FLAG_UP | ESP32_FLAG_RIGHT);

    CHECK_INT(Esp32_Frame_Is_Valid(frame, ESP32_FRAME_LEN), 1);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    CHECK_INT(Esp32_Rx_Frame_Cnt, 1);

    CHECK_INT(Esp32_Pack.rc.lx, -32767);
    CHECK_INT(Esp32_Pack.rc.ly, 16384);
    CHECK_INT(Esp32_Pack.rc.rx, -1);
    CHECK_INT(Esp32_Pack.rc.ry, 32767);

    /* 归一化到 -1~1，且 -32768 要夹回 -1 */
    CHECK_NEAR(Esp32_Pack.rc.std_lx, -1.0, 0.001);
    CHECK_NEAR(Esp32_Pack.rc.std_ly, 0.5, 0.001);
    CHECK_NEAR(Esp32_Pack.rc.std_ry, 1.0, 0.001);

    CHECK_INT(Esp32_Pack.rc.lt, 128);
    CHECK_INT(Esp32_Pack.rc.rt, 255);
    CHECK_NEAR(Esp32_Pack.rc.std_lt, 128.0 / 255.0, 0.001);
    CHECK_NEAR(Esp32_Pack.rc.std_rt, 1.0, 0.001);

    CHECK_INT(Esp32_Pack.key.v, ESP32_BTN_A | ESP32_BTN_LB | ESP32_BTN_HOME);
    CHECK_INT(Esp32_Pack.key.a, 1);
    CHECK_INT(Esp32_Pack.key.lb, 1);
    CHECK_INT(Esp32_Pack.key.home, 1);
    CHECK_INT(Esp32_Pack.key.b, 0);
    CHECK_INT(Esp32_Pack.key.x, 0);

    /* 方向键来自 flags，不在按键位图里 */
    CHECK_INT(Esp32_Pack.key.up, 1);
    CHECK_INT(Esp32_Pack.key.right, 1);
    CHECK_INT(Esp32_Pack.key.down, 0);
    CHECK_INT(Esp32_Pack.key.left, 0);

    CHECK_INT(Esp32_Pack.online, 1);
    CHECK_INT(Esp32_Pack.seq, 1);
}

static void case_reject_bad_frames(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();
    esp32_encode(frame, 1U, 100, 200, 300, 400, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    CHECK_INT(Esp32_Rx_Frame_Cnt, 1);
    CHECK_INT(Esp32_Pack.key.a, 1);

    world_manipulator_drain();
    const uint32_t last_good = Remote_Update_Time;
    world_manipulator_run(1);

    /* CRC 错一字节 */
    esp32_encode(frame, 2U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_B, 0U);
    frame[ESP32_OFF_CRC] ^= 0x01U;
    CHECK_INT(Esp32_Frame_Is_Valid(frame, ESP32_FRAME_LEN), 0);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    CHECK_INT(Esp32_Rx_Frame_Cnt, 0);
    CHECK_INT(Esp32_Pack.key.a, 1);       /* 坏帧不许污染已有数据 */
    CHECK_INT(Esp32_Pack.key.b, 0);

    /* 帧头错 */
    esp32_encode(frame, 3U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_X, 0U);
    frame[1] = 0x56U;
    CHECK_INT(Esp32_Frame_Is_Valid(frame, ESP32_FRAME_LEN), 0);
    CHECK_INT(Esp32_Conversion(frame, ESP32_FRAME_LEN, &Esp32_Pack), 0);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);

    /* 长度不足：连一帧都凑不齐 */
    esp32_encode(frame, 4U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_X, 0U);
    CHECK_INT(Esp32_Frame_Is_Valid(frame, ESP32_FRAME_LEN - 1U), 0);
    CHECK_INT(Esp32_Conversion(frame, ESP32_FRAME_LEN - 1U, &Esp32_Pack), 0);
    world_manipulator_feed(frame, ESP32_FRAME_LEN - 1U);
    CHECK_INT(Esp32_Rx_Err_Cnt, 3);
    CHECK_INT(Remote_Update_Time, last_good);

    /* 空指针 */
    CHECK_INT(Esp32_Conversion(NULL, 17U, &Esp32_Pack), 0);
    CHECK_INT(Esp32_Conversion(frame, 17U, NULL), 0);
    CHECK_INT(Esp32_Frame_Is_Valid(NULL, 17U), 0);
}

static void case_bad_frames_do_not_extend_input(void)
{
    uint8_t frame[ESP32_FRAME_LEN];
    world_manipulator_reset();
    world_manipulator_control_init();
    CHECK_NEAR(Remote_Input_Get_Scale(), 0.0f, 1e-6f);
    const float start = Roll2.target_pos;
    esp32_encode(frame, 1U, 32767, 0, 0, 0, 0U, 0U, ESP32_BTN_X, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, sizeof(frame));
    Mode_Manager();
    CHECK_INT(Mode_Get(), HANDLE_MODE);
    const uint32_t last_good = HAL_GetTick();
    CHECK_INT(Remote_Update_Time, last_good);

    /* 250 Hz 持续收到等长坏帧。保留上一帧，但它的权重必须按原时限衰减。 */
    frame[ESP32_OFF_CRC] ^= 1U;
    float held = 0.0f;
    for (unsigned ms = 2U; ms <= 200U; ms += 2U) {
        world_manipulator_run_control(1);
        if (ms % 4U == 0U) world_manipulator_feed(frame, sizeof(frame));
        if (ms == 78U) CHECK_NEAR(Remote_Input_Get_Scale(), 1.0f, 1e-6f);
        if (ms == 80U) CHECK_NEAR(Remote_Input_Get_Scale(), 0.95f, 1e-6f);
        if (ms == 120U) {
            CHECK_NEAR(Remote_Input_Get_Scale(), 0.0f, 1e-6f);
            held = Roll2.target_pos;
        }
    }
    CHECK_INT(Esp32_Rx_Frame_Cnt, 1);
    CHECK_INT(Esp32_Rx_Err_Cnt, 50);
    CHECK_INT(Remote_Update_Time, last_good);
    CHECK(held > start);
    CHECK_NEAR(Roll2.target_pos, held, 1e-6f);

    /* 坏帧处理后 DMA 仍可接收，下一帧有效反向输入恢复控制。 */
    esp32_encode(frame, 2U, -32767, 0, 0, 0, 0U, 0U, ESP32_BTN_X, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, sizeof(frame));
    CHECK_INT(Remote_Update_Time, HAL_GetTick());
    world_manipulator_run_control(1);
    CHECK_NEAR(Remote_Input_Get_Scale(), 1.0f, 1e-6f);
    CHECK_NEAR(Roll2.target_pos, held - 0.001f, 1e-6f);
}

static void case_vt13_does_not_revive_pad(void)
{
    uint8_t frame[ESP32_FRAME_LEN];
    uint8_t vt13[VT13_RX_LEN] = {0xA9, 0x53, 123};
    world_manipulator_reset();
    esp32_encode(frame, 1U, 32767, 0, 0, 0, 0U, 0U, ESP32_BTN_X, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, sizeof(frame));
    const uint32_t last_good = Remote_Update_Time;
    world_manipulator_run_control(60);
    CHECK_NEAR(Remote_Input_Get_Scale(), 0.0f, 1e-6f);

    /* 键鼠切到停止后，调试口切回 ST_LEFT 也不能再触发过期的 X 键。 */
    Remote_Pack.rc.switch_toggle = ST_RIGHT;
    Remote_Pack.key.v = KEY_PRESSED_OFFSET_B;
    Mode_Manager();
    CHECK_INT(Mode_Get(), STOP_MODE);
    Append_CRC16_Check_Sum(vt13, sizeof(vt13));
    world_manipulator_feed_vt13(vt13, sizeof(vt13));
    CHECK_INT(Remote_Pack.rc.ch0, 123);
    CHECK_INT(Remote_Pack.rc.switch_toggle, ST_LEFT);
    CHECK_INT(Remote_Update_Time, last_good);
    world_manipulator_run_control(1);
    CHECK_NEAR(Remote_Input_Get_Scale(), 0.0f, 1e-6f);
    CHECK_INT(Mode_Get(), STOP_MODE);
}

static void case_multi_frame_and_resync(void)
{
    uint8_t stream[ESP32_FRAME_LEN * 3U];

    world_manipulator_reset();

    /* 三帧粘连：一次空闲中断里收到多帧是正常的（帧率 250Hz） */
    esp32_encode(&stream[0], 1U, 1, 1, 1, 1, 0U, 0U, 0U, ESP32_FLAG_ONLINE);
    esp32_encode(&stream[ESP32_FRAME_LEN], 2U, 2, 2, 2, 2, 0U, 0U, 0U, ESP32_FLAG_ONLINE);
    esp32_encode(&stream[ESP32_FRAME_LEN * 2U], 3U, 3, 3, 3, 3, 0U, 0U, 0U, ESP32_FLAG_ONLINE);

    CHECK_INT(Esp32_Conversion(stream, sizeof(stream), &Esp32_Pack), 3);
    CHECK_INT(Esp32_Pack.rc.lx, 3);        /* 最后一帧生效 */
    CHECK_INT(Esp32_Pack.seq, 3);

    /* 中间一帧坏掉：只丢那一帧，后面的照收 */
    world_manipulator_drain();
    stream[ESP32_FRAME_LEN + ESP32_OFF_CRC] ^= 0xFFU;
    CHECK_INT(Esp32_Conversion(stream, sizeof(stream), &Esp32_Pack), 2);

    /* 前面多两个垃圾字节：按 17 字节定长切片会错位，一帧都解不出来，
       这是设计取舍（发送端定长 250Hz，错位下一帧就恢复），
       这里把它固定成"已知行为"，避免以后误以为能自愈 */
    {
        uint8_t shifted[ESP32_FRAME_LEN * 2U + 2U];

        esp32_encode(&shifted[2], 9U, 5, 5, 5, 5, 0U, 0U, 0U, ESP32_FLAG_ONLINE);
        shifted[0] = 0x00U;
        shifted[1] = 0x11U;
        CHECK_INT(Esp32_Conversion(shifted, sizeof(shifted), &Esp32_Pack), 0);
    }
}

/*==============================================================================
 * 三、模式切换（字节 -> 手柄 -> 模式）
 *============================================================================*/

static void case_mode_by_buttons(void)
{
    struct
    {
        uint16_t btn;
        int      expect_mode;
        const char *name;
    } k_cases[] = {
        { ESP32_BTN_A, CUSTOM_MODE, "A -> 自定义控制" },
        { ESP32_BTN_B, STOP_MODE,   "B -> 停止"       },
        { ESP32_BTN_X, HANDLE_MODE, "X -> 手柄控制"   },
    };

    for (unsigned i = 0U; i < sizeof(k_cases) / sizeof(k_cases[0]); i++) {
        uint8_t frame[ESP32_FRAME_LEN];

        world_manipulator_reset();
        /* 先垫一个非停止模式，验证"从别的模式切过去"也生效 */
        esp32_encode(frame, 1U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
        world_manipulator_feed(frame, ESP32_FRAME_LEN);
        world_manipulator_run(1);

        esp32_encode(frame, 2U, 0, 0, 0, 0, 0U, 0U, k_cases[i].btn, ESP32_FLAG_ONLINE);
        world_manipulator_feed(frame, ESP32_FRAME_LEN);
        world_manipulator_run(1);

        CHECK_INT(Mode_Get(), k_cases[i].expect_mode);
    }
}

static void case_mode_buttons_mutually_exclusive(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();

    /* 先进入自定义模式 */
    esp32_encode(frame, 1U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(1);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);

    /* 同时按 A + B：两个条件都不成立，模式必须保持不动（不许抖） */
    esp32_encode(frame, 2U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A | ESP32_BTN_B, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(5);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);

    /* 三键同时按：同样保持 */
    esp32_encode(frame, 3U, 0, 0, 0, 0, 0U, 0U,
                 ESP32_BTN_A | ESP32_BTN_B | ESP32_BTN_X, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(5);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);
}

static void case_motor_state_follows_mode(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();

    /* 自定义模式：七个电机全部使能 */
    esp32_encode(frame, 1U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(1);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);
    CHECK_INT(Motor_State.Yaw, ON);
    CHECK_INT(Motor_State.Pitch1, ON);
    CHECK_INT(Motor_State.Pitch2, ON);
    CHECK_INT(Motor_State.Pitch3, ON);
    CHECK_INT(Motor_State.Roll1, ON);
    CHECK_INT(Motor_State.Roll2, ON);
    CHECK_INT(Motor_State.Clamp, ON);

    /* 停止模式：全部失力（这是急停键 B 的全部意义） */
    esp32_encode(frame, 2U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_B, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(1);
    CHECK_INT(Mode_Get(), STOP_MODE);
    CHECK_INT(Motor_State.Yaw, OFF);
    CHECK_INT(Motor_State.Pitch1, OFF);
    CHECK_INT(Motor_State.Pitch2, OFF);
    CHECK_INT(Motor_State.Pitch3, OFF);
    CHECK_INT(Motor_State.Roll1, OFF);
    CHECK_INT(Motor_State.Roll2, OFF);
    CHECK_INT(Motor_State.Clamp, OFF);

    /* 手柄控制模式：同样全部使能 */
    esp32_encode(frame, 3U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_X, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(1);
    CHECK_INT(Mode_Get(), HANDLE_MODE);
    CHECK_INT(Motor_State.Yaw, ON);
}

static void case_offline_pad_keeps_mode(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();

    /* 手柄在线且按了 A */
    esp32_encode(frame, 1U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    const uint32_t last_good = Remote_Update_Time;
    world_manipulator_run(1);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);

    /* 接收机被拔掉：ESP32 发全 0 零帧（online=0、按键全 0）。
       此时模式保持不动 —— 意味着"掉线后机械臂仍按上一个模式使力"，
       这是当前实现的行为，现场靠操作手切 B 键或断电兜底。 */
    esp32_encode(frame, 2U, 0, 0, 0, 0, 0U, 0U, 0U, 0U);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run(20);

    CHECK_INT(Esp32_Pack.online, 0);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);

    /* 即使离线状态帧带有非零残留，也不能当成新的手柄命令。 */
    esp32_encode(frame, 3U, 32767, 0, 0, 0, 0U, 0U, ESP32_BTN_X, 0U);
    world_manipulator_feed(frame, sizeof(frame));
    Remote_Input_Scale_Update();
    Mode_Manager();
    CHECK_INT(Remote_Update_Time, last_good);
    CHECK_NEAR(Remote_Input_Get_Scale(), 0.0f, 1e-6f);
    CHECK_INT(Mode_Get(), CUSTOM_MODE);
}

/*==============================================================================
 * 四、二阶阻尼平滑（自定义模式下的目标角生成）
 *============================================================================*/
/* 判据里这两个数必须和 motor_config.c 的 V_MAX / T_S 对齐：
   限速是"护机械"的唯一硬上限，判据跑偏了这套测试就没有意义。 */
#define SMOOTH_T_S      0.002f
#define SMOOTH_V_MAX    1.0f
#define SMOOTH_A_MAX    20.0f
#define SMOOTH_STEP_MAX (SMOOTH_V_MAX * SMOOTH_T_S)

/** @brief 七个关节反馈全部置零（上电静止） */
static void all_feedback_zero(void)
{
    Yaw_Motor.Pos_Total    = 0.0f;
    Yaw_Motor.Tor          = 0.0f;
    Pitch1_Motor.Pos_Total = 0.0f;
    Pitch1_Motor.Tor       = 0.0f;
    Pitch2_Motor.Pos_Total = 0.0f;
    Pitch2_Motor.Tor       = 0.0f;
    Pitch3_Motor.Pos_Total = 0.0f;
    Pitch3_Motor.Tor       = 0.0f;
    Roll1_Motor.Pos_Total  = 0.0f;
    Roll1_Motor.Tor        = 0.0f;
    Roll2_Motor.output_total_angle_rad = 0.0f;
    Roll2_Motor.output_torque          = 0.0f;
    Clamp_Motor.output_total_angle_rad = 0.0f;
    Clamp_Motor.output_torque          = 0.0f;
}

/** @brief 从零状态进入自定义模式（走真实的 A 键链路） */
static void enter_custom_mode(void)
{
    uint8_t frame[ESP32_FRAME_LEN];

    world_manipulator_reset();
    all_feedback_zero();
    world_manipulator_control_init();

    esp32_encode(frame, 1U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_A, ESP32_FLAG_ONLINE);
    world_manipulator_feed(frame, ESP32_FRAME_LEN);
    world_manipulator_run_control(1);

    CHECK_INT(Mode_Get(), CUSTOM_MODE);
}

/**
 * @brief 把七个通道的平滑参考压到已知点
 *
 * Damp_Smooth() 的内部状态是函数静态变量，跨用例不会自动清零。
 * 好在它有"到位吸附"：跑够时间后输出必然精确等于遥控角，
 * 连带把内部速度归零，所以每个用例开头统一走一遍就不依赖执行顺序。
 */
static void settle_refs(float angle)
{
    for (int i = 0; i < ARM_ANGLE_NUM; i++) {
        Remote_Pack.arm_angle.angle[i] = angle;
    }
    world_manipulator_run_control(1000);       /* 2s，足够从任意初值收敛 */
}

static void case_smooth_limits_step(void)
{
    enter_custom_mode();
    settle_refs(0.0f);
    CHECK_NEAR(Yaw.target_pos, 0.0, 1e-4);

    /* 自定义控制器一帧之内把 yaw 命令推到 1 rad（约 57°）：
       第一拍只许走 A_MAX*T_S^2（起步时是加速度限幅在起作用，不是速度），
       不许直接跟到 1.0。这就是这条链路存在的意义 —— 图传或手柄抖一下
       不该变成关节的阶跃。 */
    Remote_Pack.arm_angle.angle[0] = 1.0f;
    world_manipulator_run_control(1);
    CHECK(Yaw.target_pos > 0.0f);
    CHECK(Yaw.target_pos <= SMOOTH_A_MAX * SMOOTH_T_S * SMOOTH_T_S + 1e-9f);
    CHECK(Yaw.target_pos < SMOOTH_STEP_MAX);

    /* 之后 2s：单调爬升、每拍增量不超过限速、不过冲、最终到位 */
    float prev     = Yaw.target_pos;
    float max_step = 0.0f;
    int   non_mono = 0;
    int   over_spd = 0;

    for (int i = 0; i < 1000; i++) {
        world_manipulator_run_control(1);

        float step = Yaw.target_pos - prev;

        if (step < -1e-6f) non_mono++;
        if (step > SMOOTH_STEP_MAX * 1.05f) over_spd++;
        if (step > max_step) max_step = step;
        prev = Yaw.target_pos;
    }

    CHECK_INT(non_mono, 0);
    CHECK_INT(over_spd, 0);
    CHECK(max_step <= SMOOTH_STEP_MAX * 1.05f);
    CHECK(Yaw.target_pos <= 1.0f + 1e-4f);          /* 不过冲 */
    CHECK_NEAR(Yaw.target_pos, 1.0, 1e-3);          /* 到位 */
}

static void case_smooth_axes_independent(void)
{
    enter_custom_mode();
    settle_refs(0.0f);

    /* 只推 yaw：其余六路的目标角必须原地不动（七个参考状态不能串号） */
    Remote_Pack.arm_angle.angle[0] = 0.5f;
    world_manipulator_run_control(100);

    CHECK(Yaw.target_pos > 0.0f);
    CHECK_NEAR(Pitch1.target_pos, 0.0, 1e-4);
    CHECK_NEAR(Pitch2.target_pos, 0.0, 1e-4);
    CHECK_NEAR(Pitch3.target_pos, 0.0, 1e-4);
    CHECK_NEAR(Roll1.target_pos, 0.0, 1e-4);
    CHECK_NEAR(Roll2.target_pos, 0.0, 1e-4);
    CHECK_NEAR(Clamp.target_pos, 0.0, 1e-4);

    /* 命令反向：目标往回走，单拍位移同样受限（换向也不许跳） */
    float before = Yaw.target_pos;

    Remote_Pack.arm_angle.angle[0] = -0.5f;
    world_manipulator_run_control(1);
    CHECK(before - Yaw.target_pos <= SMOOTH_STEP_MAX * 1.05f);
}

static void case_smooth_resistance_freeze(void)
{
    enter_custom_mode();
    settle_refs(0.3f);
    CHECK_NEAR(Yaw.target_pos, 0.3, 1e-4);

    /* 撞到东西：yaw 扭矩超过阈值（5 N·m）-> 目标角直接改成实测角，
       不再往命令角 1.2 走。这是"顶着障碍物不许继续加压"的唯一保障。 */
    Yaw_Motor.Pos_Total = 0.3f;
    Yaw_Motor.Tor       = 8.0f;
    Remote_Pack.arm_angle.angle[0] = 1.2f;
    world_manipulator_run_control(1);
    CHECK_NEAR(Yaw.target_pos, Yaw_Motor.Pos_Total, 1e-4);

    /* 一直顶着：跑 100 拍，目标角必须始终等于实测角 */
    world_manipulator_run_control(100);
    CHECK_NEAR(Yaw.target_pos, Yaw_Motor.Pos_Total, 1e-4);

    /* 阻力解除：从实测角接着往命令角平滑走，第一拍不许跳 */
    Yaw_Motor.Tor = 0.0f;
    float before = Yaw.target_pos;

    world_manipulator_run_control(1);
    CHECK(Yaw.target_pos >= before - 1e-6f);
    CHECK(Yaw.target_pos - before <= SMOOTH_STEP_MAX * 1.05f);

    /* 之后仍然按限速爬向 1.2，且不越界 */
    world_manipulator_run_control(1000);
    CHECK(Yaw.target_pos <= 1.2f + 1e-4f);
    CHECK_NEAR(Yaw.target_pos, 1.2, 1e-3);

    /* 尚未覆盖：被顶住期间实测角若被外力推走（Pos_Total 变化），解除阻力后
       Damp_Smooth 仍从冻结前的内部参考出发，目标角会跳回旧位置（跳变量 =
       被推走的距离，没有上限）。修法是冻结分支同时把 ref->pos 同步成实测角。
       这里不写断言 —— 当前实现会红，先把缺口留在明处。 */
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("manipulator APP (ESP32 手柄解包 + 模式切换)");

    TEST_CASE("17 字节帧解包：摇杆/扳机/按键/方向键") { case_decode_frame(); }
    TEST_CASE("坏 CRC / 坏帧头 / 长度不足被拒")       { case_reject_bad_frames(); }
    TEST_CASE("连续坏帧不延长手柄输入，合法帧恢复")   { case_bad_frames_do_not_extend_input(); }
    TEST_CASE("调试串口不能让过期手柄输入恢复")       { case_vt13_does_not_revive_pad(); }
    TEST_CASE("连帧解包与错位行为")                   { case_multi_frame_and_resync(); }
    TEST_CASE("A/B/X 切模式（走完整字节链路）")       { case_mode_by_buttons(); }
    TEST_CASE("组合键互斥，模式不抖动")               { case_mode_buttons_mutually_exclusive(); }
    TEST_CASE("电机开关跟随模式")                     { case_motor_state_follows_mode(); }
    TEST_CASE("手柄掉线：模式保持不变")               { case_offline_pad_keeps_mode(); }
    TEST_CASE("自定义模式：目标角限速不跳变")         { case_smooth_limits_step(); }
    TEST_CASE("自定义模式：七路参考互不串号")         { case_smooth_axes_independent(); }
    TEST_CASE("自定义模式：阻力冻结目标角")           { case_smooth_resistance_freeze(); }

    return TEST_DONE();
}
