/*******************************************************************************
  文 件 名   : esp32_receive.h
  版 本 号   : V1.0
  生成日期   : 2026.11.5
  最近修改   :
  功能描述   : ESP32 转发帧解包（17 字节定长，0xAA55 + seq + CRC-8）
  函数列表   : Esp32_Frame_Is_Valid / Esp32_Conversion
*******************************************************************************/
#ifndef __ESP32_RECEIVE_H
#define __ESP32_RECEIVE_H
/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define ESP32_FRAME_LEN        17U     //整帧长度，固定
#define ESP32_FRAME_HEAD0      0xAAU
#define ESP32_FRAME_HEAD1      0x55U
#define ESP32_CRC_POLY         0x07U   //CRC-8：poly 0x07 / init 0 / 不反转
/* 帧内偏移 */
#define ESP32_OFF_SEQ          2U
#define ESP32_OFF_LX           3U
#define ESP32_OFF_LY           5U
#define ESP32_OFF_RX           7U
#define ESP32_OFF_RY           9U
#define ESP32_OFF_LT           11U
#define ESP32_OFF_RT           12U
#define ESP32_OFF_BTN          13U
#define ESP32_OFF_FLAGS        15U
#define ESP32_OFF_CRC          16U
/* flags 位 */
#define ESP32_FLAG_ONLINE      (1U << 0)
#define ESP32_FLAG_UP          (1U << 1)
#define ESP32_FLAG_DOWN        (1U << 2)
#define ESP32_FLAG_LEFT        (1U << 3)
#define ESP32_FLAG_RIGHT       (1U << 4)
/* 按键位（key.v） */
#define ESP32_BTN_A            0x0001U
#define ESP32_BTN_B            0x0002U
#define ESP32_BTN_X            0x0004U
#define ESP32_BTN_Y            0x0008U
#define ESP32_BTN_LB           0x0010U
#define ESP32_BTN_RB           0x0020U
#define ESP32_BTN_LT           0x0040U
#define ESP32_BTN_RT           0x0080U
#define ESP32_BTN_VIEW         0x0100U
#define ESP32_BTN_MENU         0x0200U
#define ESP32_BTN_HOME         0x0400U
#define ESP32_BTN_L3           0x0800U
#define ESP32_BTN_R3           0x1000U
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
/* 字段名与 ESP32 侧 bsp_gamepad.h 的 Gamepad_Pack_t 一致，上层代码可直接互抄。
   中位/死区/Y 方向已在 ESP32 侧标定完，这里只拆字节 + 归一化。 */
typedef struct
{
    struct
    {
        int16_t lx, ly, rx, ry;        //摇杆原值，中位 0，±32767，ly/ry 上推为正
        float   std_lx, std_ly, std_rx, std_ry;   //-1.0 ~ +1.0
        uint8_t lt, rt;                //扳机 0~255
        float   std_lt, std_rt;        //0.0 ~ 1.0
    } rc;
    struct
    {
        uint16_t v;                    //ESP32_BTN_xxx 位掩码
        uint8_t  a, b, x, y, lb, rb, lt, rt;    //每键展开 0/1
        uint8_t  view, menu, home, l3, r3;
        uint8_t  up, down, left, right;         //方向键，斜向时两位同时为 1
    } key;
    uint8_t  online;                   //1 = 手柄在收数据；0 = 接收机没插 / 休眠
    uint16_t seq;                      //每解一帧 +1，可判断有没有新数据
} Esp32_Pack_t;
/* 本模块向外部提供的变量声明 -----------------------------------------------*/
extern Esp32_Pack_t Esp32_Pack;
extern volatile uint32_t Esp32_Rx_Frame_Cnt;   //解出的帧数，正常 250/s
extern volatile uint32_t Esp32_Rx_Err_Cnt;     //长度/帧头/CRC 不符的次数，正常为 0
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
uint8_t Esp32_Frame_Is_Valid(const uint8_t *buf, uint16_t len);
uint8_t Esp32_Conversion(const uint8_t *buf, uint16_t len, Esp32_Pack_t *pack);
#endif
