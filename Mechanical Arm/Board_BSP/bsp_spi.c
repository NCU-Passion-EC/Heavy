#include "bsp_spi.h"
#include "Control_Task.h"

#define WS2812_LowLevel    0xC0     // 0Ты
#define WS2812_HighLevel   0xF0     // 1Ты

void WS2812_Ctrl(uint8_t r,uint8_t g,uint8_t b);
void WS2812_Red(void);
void WS2812_Green(void);
void WS2812_Blue(void);
void WS2812_Off(void);
void WS2812_Rainbow(uint8_t speed);
void Key_Scan(void);

void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t txbuf[24];
    uint8_t res = 0;
    for (int i = 0; i < 8; i++)
    {
        txbuf[7-i]  = (((g>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[15-i] = (((r>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[23-i] = (((b>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
    }
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, &res, 0, 0xFFFF);
    while (WS2812_SPI_UNIT.State != HAL_SPI_STATE_READY);
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, txbuf, 24, 0xFFFF);
    for (int i = 0; i < 100; i++)
    {
        HAL_SPI_Transmit(&WS2812_SPI_UNIT, &res, 1, 0xFFFF);
    }
}

void WS2812_Red(void)   { WS2812_Ctrl(255, 0, 0); }
void WS2812_Green(void) { WS2812_Ctrl(0, 255, 0); }
void WS2812_Blue(void)  { WS2812_Ctrl(0, 0, 255); }
void WS2812_Off(void)   { WS2812_Ctrl(0, 0, 0); }
void WS2812_Rainbow(uint8_t speed)
{
    static uint16_t hue = 0;
    uint8_t r, g, b;
    uint8_t region, remain, p, q, t;

    hue = (hue + speed) % 360;

    region = hue / 60;
    remain = (hue % 60) * 255 / 60;
    p = 0;
    q = 255 - remain;
    t = remain;

    switch (region) {
        case 0: r=255; g=t;   b=0;   break;
        case 1: r=q;   g=255; b=0;   break;
        case 2: r=0;   g=255; b=t;   break;
        case 3: r=0;   g=q;   b=255; break;
        case 4: r=t;   g=0;   b=255; break;
        default:r=255; g=0;   b=q;   break;
    }
    WS2812_Ctrl(r, g, b);
}