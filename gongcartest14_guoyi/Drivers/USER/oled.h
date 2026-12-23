#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>
#include "font.h"

typedef enum { OLED_COLOR_NORMAL = 0, OLED_COLOR_REVERSED = 1 } OLED_ColorMode;

void OLED_Init(void);
void OLED_NewFrame(void);
void OLED_ShowFrame(void);
void OLED_SetPixel(uint8_t x, uint8_t y, OLED_ColorMode color);
void OLED_PrintASCIIString(uint8_t x, uint8_t y, const char *str, const ASCIIFont *font, OLED_ColorMode color);
void OLED_PrintString(uint8_t x, uint8_t y, const char *str, const Font *font, OLED_ColorMode color);

#endif
