/**
 ******************************************************************************
 * @file    arm_link_test.c
 * @brief   Custom-Controller 自定义控制器：0x0311 打包 / 0x0310 接收 在环测试
 ******************************************************************************
 * @note    被测源码：Custom-Controller/APP/Src/manipulator_comm.c
 *
 *          这一条链路是"自定义控制器 -> 图传 -> 云台"，两侧分属两个工程、
 *          两套代码，是整车里最容易"各自都能编过、拼起来不对"的地方。
 *
 *          所以本套件的重点是**跨仓闭环**：
 *            Custom_Paking() 打出的 69 字节，直接喂给云台侧真实使用的
 *            rm-common 解码器（VT13_Conversion / RM_Parser），
 *            要求解出来的 7 个关节角与电机反馈完全一致。
 *          单侧测自己那半段只能证明"我按我的理解打包了"，
 *          两端接起来对不上照样上不了场。
 *
 *          顺带覆盖：帧头/命令码/CRC 字节级布局、DMA 忙时不发、
 *          20ms 限频（0x0311 协议上限 75Hz）、0x0310 下行接收的补零与截断。
 ******************************************************************************
 */
#include <string.h>

#include "manipulator_comm.h"
#include "remote_data.h"
#include "rm_referee_protocol.h"
#include "test.h"
#include "world_arm.h"

#define PI_F 3.14159265358979f

/* 数据段前 28 字节是 7 个 float，但第 7 个（index 6）已经改成预留位、固定发 0，
 * 夹爪改用键盘控制。所以逐值校验只覆盖前 6 个，第 7 个单独断言必须为 0。 */
#define ARM_JOINT_ACTIVE   6U

/*==============================================================================
 * 参考实现：与两套实现都无关的逐位 CRC
 *============================================================================*/

static uint8_t ref_crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0xFFU;

    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = ((crc & 0x01U) != 0U) ? (uint8_t)((crc >> 1) ^ 0x8CU)
                                        : (uint8_t)(crc >> 1);
        }
    }
    return crc;
}

static uint16_t ref_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = ((crc & 0x0001U) != 0U) ? (uint16_t)((crc >> 1) ^ 0x8408U)
                                          : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/*==============================================================================
 * 一、组帧
 *============================================================================*/

static void case_pack_layout(void)
{
    static const float k_joints[ARM_JOINT_NUM] = { 0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f, 1.25f };
    uint8_t  frame[ARM_TX_LEN];
    uint16_t len;

    world_arm_reset();
    world_arm_set_joints(k_joints);
    world_arm_set_clamp(0U, k_joints[6]);

    len = Custom_Paking(frame, 0x3CU);

    /* ---- 帧结构：A5 / 长度 60 / seq / CRC8 / cmd 0x0311 / 帧尾 CRC16 ---- */
    CHECK_INT(len, ARM_TX_LEN);
    CHECK_INT(ARM_TX_LEN, 69);
    CHECK_INT(frame[0], 0xA5);
    CHECK_INT(frame[1], 0x3C);            /* data_length = 60 低字节 */
    CHECK_INT(frame[2], 0x00);            /* 高字节 */
    CHECK_INT(frame[3], 0x3C);            /* seq */
    CHECK_INT(frame[4], ref_crc8(frame, 4U));
    CHECK_INT(frame[5], 0x11);            /* cmd_id = 0x0311 小端 */
    CHECK_INT(frame[6], 0x03);

    /* ---- 数据段前 24 字节 = 6 个参与控制的角度，小端，顺序与关节一致 ---- */
    for (unsigned i = 0U; i < ARM_JOINT_ACTIVE; i++) {
        float got;
        memcpy(&got, &frame[7U + i * 4U], sizeof(float));
        CHECK_NEAR(got, k_joints[i], 1e-6);
    }

    /* ---- 第 7 个（index 6）是预留位：不管夹爪反馈是多少，都必须发 0 ---- */
    {
        float reserved;
        memcpy(&reserved, &frame[7U + ARM_JOINT_ACTIVE * 4U], sizeof(float));
        CHECK_NEAR(reserved, 0.0f, 1e-6);
    }

    /* ---- 数据段其余 32 字节必须是 0（协议留给以后扩展，不能带脏数据） ---- */
    for (unsigned i = ARM_JOINT_NUM * 4U; i < ARM_TX_DATA_LEN; i++) {
        if (frame[7U + i] != 0U) {
            CHECK_INT(frame[7U + i], 0);
            break;
        }
    }

    /* ---- 帧尾 CRC16：低字节在前 ---- */
    {
        uint16_t expect = ref_crc16(frame, ARM_TX_LEN - 2U);
        CHECK_INT(frame[ARM_TX_LEN - 2U], (uint8_t)(expect & 0xFFU));
        CHECK_INT(frame[ARM_TX_LEN - 1U], (uint8_t)(expect >> 8));
    }
}

/*==============================================================================
 * 二、跨仓闭环：Custom-Controller 打包 -> 云台侧解码
 *============================================================================*/

static void case_roundtrip_via_gimbal_decoder(void)
{
    /* 云台侧真正在用的是 rm-common 的 VT13_Conversion（见 Gimbal/BSP/Src/bsp_usart.c），
       这里把它接上来做端到端验证 */
    static const float k_joints[ARM_JOINT_NUM] = { 1.0f, -1.5f, 2.0f, -PI_F, 0.0f, 3.0f, 0.75f };
    Remote_Pack_t  pack;
    VT13_Rx_Struct internal;
    uint8_t  frame[ARM_TX_LEN];
    uint16_t len;

    world_arm_reset();
    world_arm_set_joints(k_joints);
    world_arm_set_clamp(0U, k_joints[6]);

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    len = Custom_Paking(frame, 0U);
    CHECK_INT(len, ARM_TX_LEN);

    /* 0x0311 不是遥控帧，所以返回值（遥控帧数）必须是 0 */
    CHECK_INT(VT13_Conversion(frame, &internal, len, &pack), 0);
    CHECK_INT(pack.arm_angle.cnt, 1);
    CHECK_INT(internal.cmdID, IMAGE_LINK_CMD_CUSTOM_CTRL);

    for (unsigned i = 0U; i < ARM_JOINT_ACTIVE; i++) {
        CHECK_NEAR(pack.arm_angle.angle[i], k_joints[i], 1e-6);
    }
    /* 预留位解出来必须是 0，不能是夹爪反馈 */
    CHECK_NEAR(pack.arm_angle.angle[ARM_JOINT_ACTIVE], 0.0f, 1e-6);
}

static void case_roundtrip_via_referee_parser(void)
{
    /* 另一条路径：裁判系统解析器 + 快照，验证 60 字节数据段原样落地 */
    static const float k_joints[ARM_JOINT_NUM] = { -0.5f, 0.25f, -0.125f, 0.0625f, 1.0f, -1.0f, 3.14f };
    RM_Referee_Ctx_t ctx;
    uint8_t  frame[ARM_TX_LEN];
    uint16_t len;

    world_arm_reset();
    world_arm_set_joints(k_joints);
    world_arm_set_clamp(0U, k_joints[6]);

    RM_Referee_Ctx_Init(&ctx);
    len = Custom_Paking(frame, 1U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, frame, len, 1234U), 1);
    CHECK_INT(ctx.ref.data_len[RM_IDX_CUSTOM_CONTROL], ARM_TX_DATA_LEN);
    CHECK_MEM(&ctx.ref.custom_control.data[0], &frame[7], ARM_TX_DATA_LEN);

    for (unsigned i = 0U; i < ARM_JOINT_ACTIVE; i++) {
        float got;
        memcpy(&got, &ctx.ref.custom_control.data[i * 4U], sizeof(float));
        CHECK_NEAR(got, k_joints[i], 1e-6);
    }
    /* 预留位在原始数据段里同样必须是 0 */
    {
        float reserved;
        memcpy(&reserved, &ctx.ref.custom_control.data[ARM_JOINT_ACTIVE * 4U], sizeof(float));
        CHECK_NEAR(reserved, 0.0f, 1e-6);
    }
}

static void case_multi_frame_counting(void)
{
    /* 连续打三帧：云台侧的 cnt 应累加，说明链路不是"偶尔漏一帧" */
    Remote_Pack_t  pack;
    VT13_Rx_Struct internal;
    uint8_t  frame[ARM_TX_LEN];

    world_arm_reset();
    world_arm_set_joints((const float[ARM_JOINT_NUM]){ 0, 0, 0, 0, 0, 0, 0 });
    world_arm_set_clamp(0U, 0.0f);

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    for (uint8_t seq = 0U; seq < 3U; seq++) {
        uint16_t len = Custom_Paking(frame, seq);
        (void)VT13_Conversion(frame, &internal, len, &pack);
    }
    CHECK_INT(pack.arm_angle.cnt, 3);
}

/*==============================================================================
 * 三、发送时机（限频 / DMA 忙）
 *============================================================================*/

static void case_send_rate_limit(void)
{
    uint8_t frame[ARM_TX_LEN];

    world_arm_reset();
    world_arm_set_joints((const float[ARM_JOINT_NUM]){ 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f });
    world_arm_set_clamp(0U, 0.7f);
    (void)frame;

    /* 第一帧立刻发 */
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 1);

    /* 同一个 tick 再调：必须被 20ms 限频挡住 */
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 1);

    /* 10ms 后仍然不够 */
    world_arm_tick_advance(10U);
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 1);

    /* 20ms 到了才发 */
    world_arm_tick_advance(12U);
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 2);

    /* 限频满足但 DMA 还在忙：不许动发送缓冲 */
    world_arm_tick_advance(30U);
    world_arm_set_dma_busy(1);
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 2);

    /* DMA 空了才发 */
    world_arm_set_dma_busy(0);
    Arm_Send_Data();
    CHECK_INT(world_arm_tx_count(), 3);
}

static void case_send_frame_is_legal(void)
{
    uint16_t len = 0U;
    const uint8_t *tx;

    world_arm_reset();
    world_arm_set_joints((const float[ARM_JOINT_NUM]){ 1, 2, 3, 4, 5, 6, 7 });
    world_arm_set_clamp(0U, 7.0f);

    Arm_Send_Data();
    tx = world_arm_last_tx(&len);

    /* 真正发出去的字节必须是一帧合法 0x0311：发错长度/发错 CRC 在场上
       就是"自定义控制器明明在动，云台不动" */
    CHECK_INT(len, ARM_TX_LEN);
    CHECK_INT(tx[0], 0xA5);
    CHECK_INT(RM_CRC8_Verify(tx), 1);
    CHECK_INT(RM_CRC16_Verify(tx, len), 1);
    CHECK_INT(RM_Cmd_Index_Of((uint16_t)(tx[5] | (tx[6] << 8))), RM_IDX_CUSTOM_CONTROL);
}

/*==============================================================================
 * 四、下行 0x0310 接收
 *============================================================================*/

static uint16_t build_custom_data_frame(uint8_t *out, const uint8_t *payload,
                                        uint16_t payload_len)
{
    return RM_Frame_Pack(out, RM_MAX_FRAME_LEN, RM_CMD_ROBOT_CUSTOM_DATA,
                         payload, payload_len, 0U);
}

static void case_receive_custom_data(void)
{
    uint8_t stream[RM_MAX_FRAME_LEN + 32U];
    uint8_t payload[RM_CUSTOM_DATA_2_LEN];
    uint16_t len;

    world_arm_reset();

    /* 1) 满 300 字节：整段收下 */
    for (unsigned i = 0U; i < sizeof(payload); i++) {
        payload[i] = (uint8_t)(i * 7U + 1U);
    }
    len = build_custom_data_frame(stream, payload, RM_CUSTOM_DATA_2_LEN);
    Arm_Conversion(stream, len, &Arm_Pack);
    CHECK_INT(Arm_Pack.frame_cnt, 1);
    CHECK_INT(Arm_Pack.data_len, RM_CUSTOM_DATA_2_LEN);
    CHECK_MEM(Arm_Pack.data, payload, RM_CUSTOM_DATA_2_LEN);

    /* 2) 只来 20 字节：后面必须补 0，不能读到上一帧残留 */
    memset(payload, 0xAB, sizeof(payload));
    len = build_custom_data_frame(stream, payload, 20U);
    Arm_Conversion(stream, len, &Arm_Pack);
    CHECK_INT(Arm_Pack.frame_cnt, 2);
    CHECK_INT(Arm_Pack.data_len, 20);
    CHECK_INT(Arm_Pack.data[19], 0xAB);
    CHECK_INT(Arm_Pack.data[20], 0);
    CHECK_INT(Arm_Pack.data[299], 0);

    /* 3) 坏 CRC：整帧丢弃，旧内容不变 */
    memcpy(payload, Arm_Pack.data, 20U);
    len = build_custom_data_frame(stream, payload, 20U);
    stream[len - 1U] ^= 0x01U;
    Arm_Conversion(stream, len, &Arm_Pack);
    CHECK_INT(Arm_Pack.frame_cnt, 2);
    CHECK_INT(Arm_Pack.data_len, 20);

    /* 4) 分两片喂：解析器要把残帧拼起来 */
    len = build_custom_data_frame(stream, payload, 20U);
    Arm_Conversion(stream, 7U, &Arm_Pack);
    Arm_Conversion(&stream[7], (uint16_t)(len - 7U), &Arm_Pack);
    CHECK_INT(Arm_Pack.frame_cnt, 3);
    CHECK_INT(Arm_Pack.data_len, 20);

    /* 5) 别的命令码（0x0311 自己回环）不写进下行数据 */
    {
        uint8_t tx[ARM_TX_LEN];
        world_arm_set_joints((const float[ARM_JOINT_NUM]){ 0, 0, 0, 0, 0, 0, 0 });
        world_arm_set_clamp(0U, 0.0f);
        len = Custom_Paking(tx, 0U);
        Arm_Conversion(tx, len, &Arm_Pack);
        CHECK_INT(Arm_Pack.frame_cnt, 3);      /* 没有增加 */
    }
}

/*==============================================================================
 * 五、夹爪角度换算
 *============================================================================*/

static void case_clamp_target(void)
{
    world_arm_reset();

    /* cnt / limit * 2π：编码器计数换算成关节弧度 */
    Clamp_Target_Get(0, 1000U);
    CHECK_NEAR(Clamp_Pos_Delta, 0.0, 1e-6);

    Clamp_Target_Get(1000, 1000U);
    CHECK_NEAR(Clamp_Pos_Delta, 2.0 * PI_F, 1e-5);

    Clamp_Target_Get(500, 1000U);
    CHECK_NEAR(Clamp_Pos_Delta, PI_F, 1e-5);

    /* 负向也能算（夹爪往回走） */
    Clamp_Target_Get(-250, 1000U);
    CHECK_NEAR(Clamp_Pos_Delta, -PI_F / 2.0, 1e-5);
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("custom-controller APP (0x0311 上传 / 0x0310 下行)");

    TEST_CASE("0x0311 帧布局与 CRC（逐字节）")     { case_pack_layout(); }
    TEST_CASE("跨仓闭环：打包 -> 云台解码")        { case_roundtrip_via_gimbal_decoder(); }
    TEST_CASE("跨仓闭环：裁判系统解析器")          { case_roundtrip_via_referee_parser(); }
    TEST_CASE("连续多帧计数")                      { case_multi_frame_counting(); }
    TEST_CASE("发送限频 20ms 与 DMA 忙保护")       { case_send_rate_limit(); }
    TEST_CASE("实际发出的字节是合法 0x0311")       { case_send_frame_is_legal(); }
    TEST_CASE("下行 0x0310：补零/截断/坏 CRC/分片") { case_receive_custom_data(); }
    TEST_CASE("夹爪角度换算")                      { case_clamp_target(); }

    return TEST_DONE();
}
