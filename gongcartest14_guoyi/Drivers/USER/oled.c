#include "oled.h"
#include "gpio.h"
#include "spi.h"
#include <stdbool.h>
#include <string.h>

#define OLED_WIDTH 128
#define OLED_PAGES 8
#define OLED_CMD 0
#define OLED_DATA 1
#define ASCII_FIRST 32U
#define ASCII_LAST 126U

static uint8_t gram[OLED_PAGES][OLED_WIDTH];

static void set_pixel(uint16_t x, uint16_t y, bool on) {
    if (x >= OLED_WIDTH || y >= OLED_PAGES * 8U) return;
    uint8_t mask = (uint8_t)(1U << (y % 8U));
    if (on) gram[y / 8U][x] |= mask;
    else gram[y / 8U][x] &= (uint8_t)~mask;
}

static void fill_rect(uint16_t x, uint16_t y, uint16_t width, uint16_t height) {
    for (uint16_t row = 0U; row < height; ++row) {
        for (uint16_t column = 0U; column < width; ++column) {
            set_pixel(x + column, y + row, true);
        }
    }
}

static void draw_glyph(uint16_t x, uint16_t y, uint8_t width, uint8_t height,
                       const uint8_t *bitmap, OLED_ColorMode color) {
    if (color == OLED_COLOR_REVERSED) fill_rect(x, y, width, height);

    for (uint8_t row = 0U; row < height; ++row) {
        for (uint8_t column = 0U; column < width; ++column) {
            uint16_t index = (uint16_t)(row / 8U) * width + column;
            bool pixel_on = (bitmap[index] & (uint8_t)(1U << (row % 8U))) != 0U;
            if (pixel_on) {
                set_pixel(x + column, y + row, color == OLED_COLOR_NORMAL);
            }
        }
    }
}

static void draw_ascii_char(uint16_t x, uint16_t y, uint8_t character,
                            const ASCIIFont *font, OLED_ColorMode color) {
    if (character < ASCII_FIRST || character > ASCII_LAST) character = '?';
    uint16_t glyph_size = (uint16_t)font->w * ((font->h + 7U) / 8U);
    uint16_t glyph_index = (uint16_t)(character - ASCII_FIRST);
    draw_glyph(x, y, font->w, font->h, font->chars + glyph_index * glyph_size, color);
}

static uint8_t utf8_sequence_length(const unsigned char *text) {
    if (text[0] < 0x80U) return 1U;
    if ((text[0] & 0xE0U) == 0xC0U) return 2U;
    if ((text[0] & 0xF0U) == 0xE0U) return 3U;
    if ((text[0] & 0xF8U) == 0xF0U) return 4U;
    return 1U;
}

static const uint8_t *find_glyph(const Font *font, const unsigned char *text,
                                 uint8_t sequence_length) {
    if (font->chars == NULL || font->len == 0U || sequence_length > font->len) return NULL;

    uint16_t bitmap_size = (uint16_t)font->w * ((font->h + 7U) / 8U);
    uint16_t glyph_size = font->len + bitmap_size;
    for (uint8_t i = 0U; i < font->count; ++i) {
        const uint8_t *glyph = font->chars + (uint16_t)i * glyph_size;
        if (memcmp(glyph, text, sequence_length) == 0) return glyph + font->len;
    }
    return NULL;
}

static void oled_write(uint8_t value, uint8_t mode) {
    HAL_GPIO_WritePin(OLED_RS_GPIO_Port, OLED_RS_Pin, mode ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, &value, 1, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_SET);
}

static void oled_cmd(uint8_t command) { oled_write(command, OLED_CMD); }

void OLED_Init(void) {
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_SET);
    oled_cmd(0xAE); oled_cmd(0x20); oled_cmd(0x10); oled_cmd(0xB0);
    oled_cmd(0xC8); oled_cmd(0x00); oled_cmd(0x10); oled_cmd(0x40);
    oled_cmd(0x81); oled_cmd(0x7F); oled_cmd(0xA1); oled_cmd(0xA6);
    oled_cmd(0xA8); oled_cmd(0x3F); oled_cmd(0xA4); oled_cmd(0xD3);
    oled_cmd(0x00); oled_cmd(0xD5); oled_cmd(0x80); oled_cmd(0x8D);
    oled_cmd(0x14); oled_cmd(0xAF);
    OLED_NewFrame(); OLED_ShowFrame();
}

void OLED_NewFrame(void) { memset(gram, 0, sizeof(gram)); }

void OLED_ShowFrame(void) {
    for (uint8_t page = 0; page < OLED_PAGES; ++page) {
        oled_cmd(0xB0 + page); oled_cmd(0x00); oled_cmd(0x10);
        HAL_GPIO_WritePin(OLED_RS_GPIO_Port, OLED_RS_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_RESET);
        HAL_SPI_Transmit(&hspi1, gram[page], OLED_WIDTH, HAL_MAX_DELAY);
        HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_SET);
    }
}

void OLED_SetPixel(uint8_t x, uint8_t y, OLED_ColorMode color) {
    if (x >= OLED_WIDTH || y >= 64) return;
    if (color == OLED_COLOR_NORMAL) set_pixel(x, y, true);
    else if (color == OLED_COLOR_REVERSED) set_pixel(x, y, false);
}

void OLED_PrintASCIIString(uint8_t x, uint8_t y, const char *str, const ASCIIFont *font, OLED_ColorMode color) {
    if (str == NULL || font == NULL || font->chars == NULL || font->w == 0U || font->h == 0U) return;

    uint16_t cursor_x = x;
    uint16_t cursor_y = y;
    while (*str != '\0' && cursor_y < OLED_PAGES * 8U) {
        if (*str == '\n') {
            cursor_x = x;
            cursor_y += font->h;
        } else {
            if (cursor_x + font->w > OLED_WIDTH) break;
            draw_ascii_char(cursor_x, cursor_y, (uint8_t)*str, font, color);
            cursor_x += font->w;
        }
        ++str;
    }
}

void OLED_PrintString(uint8_t x, uint8_t y, const char *str, const Font *font, OLED_ColorMode color) {
    if (str == NULL || font == NULL || font->w == 0U || font->h == 0U) return;

    uint16_t cursor_x = x;
    uint16_t cursor_y = y;
    const unsigned char *text = (const unsigned char *)str;
    while (*text != '\0' && cursor_y < OLED_PAGES * 8U) {
        if (*text == '\n') {
            cursor_x = x;
            cursor_y += font->h;
            ++text;
            continue;
        }

        uint8_t sequence_length = utf8_sequence_length(text);
        if (sequence_length == 1U) {
            if (font->ascii == NULL || font->ascii->chars == NULL) break;
            if (cursor_x + font->ascii->w > OLED_WIDTH) break;
            draw_ascii_char(cursor_x, cursor_y, *text, font->ascii, color);
            cursor_x += font->ascii->w;
        } else {
            if (cursor_x + font->w > OLED_WIDTH) break;
            const uint8_t *bitmap = find_glyph(font, text, sequence_length);
            if (bitmap != NULL) {
                draw_glyph(cursor_x, cursor_y, font->w, font->h, bitmap, color);
            } else if (font->ascii != NULL && font->ascii->chars != NULL) {
                draw_ascii_char(cursor_x, cursor_y, '?', font->ascii, color);
            }
            cursor_x += font->w;
        }
        text += sequence_length;
    }
}
