#ifndef __WS2812_H__
#define __WS2812_H__
 
 
#include "main.h" 


#define WS2812_SPI_UNIT     hspi6
extern SPI_HandleTypeDef WS2812_SPI_UNIT;
 
extern void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b);
extern void WS2812_Red(void);
extern void WS2812_Green(void);
extern void WS2812_Blue(void);
extern void WS2812_Off(void);
extern void WS2812_Rainbow(uint8_t speed);

#endif
