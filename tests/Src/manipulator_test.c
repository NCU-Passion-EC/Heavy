/**
 ******************************************************************************
 * @file    manipulator_test.c
 * @brief   Manipulator 机械臂：ESP32 手柄解包 + 模式切换 在环测试
 ******************************************************************************
 * @note    被测源码：Manipulator/APP/Src/esp32_receive.c（17 字节定长帧解析）
 *                Manipulator/APP/Src/mode_manager.c（A/B/X 三键切模式）
 *
 *          这里刻意做成"字节流 -> 手柄 -> 模式"的完整链路：
 *          测试自己按协议字节图组帧（不进被测代码），丢给 Esp32_Conversion，
 *          再跑 Mode_Manager，最后断言模式与电机开关。
 *          这样一旦 ESP32 侧改了字段顺序或 CRC 参数，这里第一时间就会红。
 *
 *          为什么值得测：
 *            · 手柄解包错一位 = 摇杆方向错乱、按键不响应，但代码"看起来没报错"；
 *            · 模式键不做互斥 = 同时按 A+B 时模式在两态之间抖动，
 *              机械臂会一半电机使能一半失能，非常危险；
 *            · CRC 参数（poly/init/反射）只要错一个，帧全被丢，现象是"手柄没反应"。
 ******************************************************************************
 */
#include <string.h>

#include "esp32_receive.h"
#include "mode_manager.h"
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

    /* 长度不足：连一帧都凑不齐 */
    esp32_encode(frame, 4U, 0, 0, 0, 0, 0U, 0U, ESP32_BTN_X, 0U);
    CHECK_INT(Esp32_Frame_Is_Valid(frame, ESP32_FRAME_LEN - 1U), 0);
    CHECK_INT(Esp32_Conversion(frame, ESP32_FRAME_LEN - 1U, &Esp32_Pack), 0);

    /* 空指针 */
    CHECK_INT(Esp32_Conversion(NULL, 17U, &Esp32_Pack), 0);
    CHECK_INT(Esp32_Conversion(frame, 17U, NULL), 0);
    CHECK_INT(Esp32_Frame_Is_Valid(NULL, 17U), 0);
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
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("manipulator APP (ESP32 手柄解包 + 模式切换)");

    TEST_CASE("17 字节帧解包：摇杆/扳机/按键/方向键") { case_decode_frame(); }
    TEST_CASE("坏 CRC / 坏帧头 / 长度不足被拒")       { case_reject_bad_frames(); }
    TEST_CASE("连帧解包与错位行为")                   { case_multi_frame_and_resync(); }
    TEST_CASE("A/B/X 切模式（走完整字节链路）")       { case_mode_by_buttons(); }
    TEST_CASE("组合键互斥，模式不抖动")               { case_mode_buttons_mutually_exclusive(); }
    TEST_CASE("电机开关跟随模式")                     { case_motor_state_follows_mode(); }
    TEST_CASE("手柄掉线：模式保持不变")               { case_offline_pad_keeps_mode(); }

    return TEST_DONE();
}
