// Minimal ST7735R driver for the Adafruit 1.8" 160x128 TFT on SPI2.
// Pins (from main.h): TFT_CS = PB12, TFT_DC = PB11, TFT_RST = PB10, TFT_LITE = PA8.
#ifndef ST7735_H
#define ST7735_H

#include <stdint.h>

// Landscape: 160 wide x 128 tall
#define ST7735_WIDTH  160
#define ST7735_HEIGHT 128

// Panel variant. Adafruit ships "black tab" (no offset, RGB order) and
// "green tab" (2/1 pixel offset, BGR order) panels. If the image is shifted
// by a pixel or two, or red and blue are swapped, set this to 1.
#define ST7735_GREENTAB 0

// RGB565 colours
#define ST7735_BLACK   0x0000
#define ST7735_WHITE   0xFFFF
#define ST7735_RED     0xF800
#define ST7735_GREEN   0x07E0
#define ST7735_BLUE    0x001F
#define ST7735_CYAN    0x07FF
#define ST7735_YELLOW  0xFFE0
#define ST7735_GRAY    0x8410

void ST7735_Init(void);
void ST7735_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void ST7735_FillScreen(uint16_t color);
// Streamed pixel writes (big-endian RGB565 bytes), for images / graphs
void ST7735_StartWrite(uint16_t x, uint16_t y, uint16_t w, uint16_t h);
void ST7735_Write(const uint8_t *data, uint16_t len);
void ST7735_EndWrite(void);
// 5x7 font in a 6x8 cell, scaled by `scale`. Each character cell is fully
// painted (fg + bg), so redrawing text over old text never flickers.
void ST7735_DrawString(uint16_t x, uint16_t y, const char *s,
                       uint16_t fg, uint16_t bg, uint8_t scale);

#endif
