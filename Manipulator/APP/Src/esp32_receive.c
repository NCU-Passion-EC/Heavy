/*******************************************************************************
  文 件 名   : esp32_receive.c
  版 本 号   : V1.0
  生成日期   : 2026.11.5
  最近修改   :
  功能描述   : ESP32 转发帧解包
  函数列表   : Esp32_Frame_Is_Valid / Esp32_Conversion / Esp32_Decode
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "esp32_receive.h"
#include <string.h>
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
Esp32_Pack_t Esp32_Pack;
volatile uint32_t Esp32_Rx_Frame_Cnt;
volatile uint32_t Esp32_Rx_Err_Cnt;

/* 内部函数原型声明 ----------------------------------------------------------*/
static void    Esp32_Decode(const uint8_t *buf, Esp32_Pack_t *pack);
static uint8_t Esp32_Crc8(const uint8_t *buf, uint16_t len);
static int16_t Esp32_GetI16(const uint8_t *buf);
static float   Esp32_Axis_To_Std(int16_t v);
static uint8_t Esp32_Bit(uint16_t bits, uint16_t mask);

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief        判断 buf 处是不是一整帧（帧头 + CRC 双重确认）
  * @param[in]    buf：候选帧首地址，len：可用字节数
  * @retval        1 = 是；0 = 不是
  * @attention    CRC 覆盖偏移 2..15（seq 到 flags），帧头不参与。
*/
uint8_t Esp32_Frame_Is_Valid(const uint8_t *buf, uint16_t len)
{
    if((buf == NULL) || (len < ESP32_FRAME_LEN))
    {
        return 0U;
    }
    if((buf[0] != ESP32_FRAME_HEAD0) || (buf[1] != ESP32_FRAME_HEAD1))
    {
        return 0U;
    }
    if(Esp32_Crc8(&buf[ESP32_OFF_SEQ], ESP32_OFF_CRC - ESP32_OFF_SEQ) != buf[ESP32_OFF_CRC])
    {
        return 0U;
    }
    return 1U;
}

/**
  * @brief        把一批字节里的所有完整帧解出来
  * @param[in]    buf：DMA 缓冲首地址，len：空闲中断给出的实际字节数
  * @param[out]    pack：解包结果
  * @retval        成功解出的帧数
  * @attention    1) 正常每批就是 1 帧；连发粘连时（帧率调高、空闲中断没来得及产生）
  *                会一次来多帧，按 17 字节切片逐个校验；
  *             2) 校验不过只丢那 17 字节，不做滑窗重同步 —— 发送端 250Hz 定长发送，
  *                CRC 错的帧本来就该丢，下一帧 4ms 后就来。
*/
uint8_t Esp32_Conversion(const uint8_t *buf, uint16_t len, Esp32_Pack_t *pack)
{
    uint8_t  frames = 0U;
    uint16_t i;

    if((buf == NULL) || (pack == NULL))
    {
        return 0U;
    }
    for(i = 0U; (uint16_t)(i + ESP32_FRAME_LEN) <= len; i = (uint16_t)(i + ESP32_FRAME_LEN))
    {
        if(Esp32_Frame_Is_Valid(&buf[i], ESP32_FRAME_LEN) != 0U)
        {
            Esp32_Decode(&buf[i], pack);
            frames++;
        }
    }
    Esp32_Rx_Frame_Cnt += frames;
    return frames;
}

/**
  * @brief        解一帧，写进 pack
  * @param[in]    buf：帧首地址（已通过 Esp32_Frame_Is_Valid）
  * @param[out]    pack：解包结果
  * @retval        none
  * @attention    1) 布局见 esp32_receive.h；
  *             2) 中位/死区/Y 方向已在 ESP32 侧标定完，这里只拆字节 + 归一化，
  *                再标定一次会让死区叠加、Y 轴翻回去；
  *             3) online 由帧里的 flags 给出：接收机没插/手柄休眠时 ESP32 发全 0 零帧。
*/
static void Esp32_Decode(const uint8_t *buf, Esp32_Pack_t *pack)
{
    uint16_t btn;
    uint8_t  flags;
    int16_t  lx, ly, rx, ry;

    lx = Esp32_GetI16(&buf[ESP32_OFF_LX]);
    ly = Esp32_GetI16(&buf[ESP32_OFF_LY]);
    rx = Esp32_GetI16(&buf[ESP32_OFF_RX]);
    ry = Esp32_GetI16(&buf[ESP32_OFF_RY]);

    pack->rc.lx     = lx;
    pack->rc.ly     = ly;
    pack->rc.rx     = rx;
    pack->rc.ry     = ry;
    pack->rc.std_lx = Esp32_Axis_To_Std(lx);
    pack->rc.std_ly = Esp32_Axis_To_Std(ly);
    pack->rc.std_rx = Esp32_Axis_To_Std(rx);
    pack->rc.std_ry = Esp32_Axis_To_Std(ry);

    pack->rc.lt     = buf[ESP32_OFF_LT];
    pack->rc.rt     = buf[ESP32_OFF_RT];
    pack->rc.std_lt = (float)buf[ESP32_OFF_LT] / 255.0f;
    pack->rc.std_rt = (float)buf[ESP32_OFF_RT] / 255.0f;

    btn = (uint16_t)((uint16_t)buf[ESP32_OFF_BTN] |
                     ((uint16_t)buf[ESP32_OFF_BTN + 1U] << 8));
    flags = buf[ESP32_OFF_FLAGS];

    pack->key.v    = btn;
    pack->key.a    = Esp32_Bit(btn, ESP32_BTN_A);
    pack->key.b    = Esp32_Bit(btn, ESP32_BTN_B);
    pack->key.x    = Esp32_Bit(btn, ESP32_BTN_X);
    pack->key.y    = Esp32_Bit(btn, ESP32_BTN_Y);
    pack->key.lb   = Esp32_Bit(btn, ESP32_BTN_LB);
    pack->key.rb   = Esp32_Bit(btn, ESP32_BTN_RB);
    pack->key.lt   = Esp32_Bit(btn, ESP32_BTN_LT);
    pack->key.rt   = Esp32_Bit(btn, ESP32_BTN_RT);
    pack->key.view = Esp32_Bit(btn, ESP32_BTN_VIEW);
    pack->key.menu = Esp32_Bit(btn, ESP32_BTN_MENU);
    pack->key.home = Esp32_Bit(btn, ESP32_BTN_HOME);
    pack->key.l3   = Esp32_Bit(btn, ESP32_BTN_L3);
    pack->key.r3   = Esp32_Bit(btn, ESP32_BTN_R3);

    pack->key.up    = Esp32_Bit((uint16_t)flags, (uint16_t)ESP32_FLAG_UP);
    pack->key.down  = Esp32_Bit((uint16_t)flags, (uint16_t)ESP32_FLAG_DOWN);
    pack->key.left  = Esp32_Bit((uint16_t)flags, (uint16_t)ESP32_FLAG_LEFT);
    pack->key.right = Esp32_Bit((uint16_t)flags, (uint16_t)ESP32_FLAG_RIGHT);

    pack->online = Esp32_Bit((uint16_t)flags, (uint16_t)ESP32_FLAG_ONLINE);
    pack->seq++;
}

/**
  * @brief        CRC-8（poly 0x07，init 0，不反转、不异或输出）
  * @param[in]    buf：数据首地址，len：字节数
  * @retval        CRC 值
  * @attention    必须和 ESP32 侧 GP_Uart_Crc8() 参数完全一致。
*/
static uint8_t Esp32_Crc8(const uint8_t *buf, uint16_t len)
{
    uint8_t  crc = 0x00U;
    uint16_t i;
    uint8_t  b;

    for(i = 0U; i < len; i++)
    {
        crc ^= buf[i];
        for(b = 0U; b < 8U; b++)
        {
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ ESP32_CRC_POLY)
                                        : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/**
  * @brief        小端取 int16
  * @param[in]    buf：首地址（至少 2 字节）
  * @retval        有符号值
*/
static int16_t Esp32_GetI16(const uint8_t *buf)
{
    return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

/**
  * @brief        int16 摇杆 → -1.0f ~ +1.0f
  * @param[in]    v：摇杆原值
  * @retval        归一化结果
  * @attention    -32768/32767 会略小于 -1，最后夹一下。
*/
static float Esp32_Axis_To_Std(int16_t v)
{
    float f = (float)v / 32767.0f;

    if(f >  1.0f) { f =  1.0f; }
    if(f < -1.0f) { f = -1.0f; }
    return f;
}

/**
  * @brief        位掩码取单个位
  * @param[in]    bits：位掩码，mask：要取的位
  * @retval        0 或 1
*/
static uint8_t Esp32_Bit(uint16_t bits, uint16_t mask)
{
    return (uint8_t)(((bits & mask) != 0U) ? 1U : 0U);
}
