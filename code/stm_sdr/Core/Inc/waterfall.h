// Scrolling waterfall of the I/Q spectrum on the ST7735.
#ifndef WATERFALL_H
#define WATERFALL_H

#include <stdint.h>

#define WF_Y     14      // top of the waterfall on screen
#define WF_ROWS  100     // height in pixels (newest row at the top)
#define WF_X     32      // left edge: the dBm scale sits in x = 0..31
#define WF_W     128     // width in pixels, one pixel per FFT bin

void Waterfall_Init(void);
// Call from the ADC DMA callback with a block of raw dual-ADC words
// (bits 15:0 = I, bits 31:16 = Q). Copies samples only if the last block
// has been processed, so it is cheap and never blocks.
void Waterfall_PushSamples(const uint32_t *raw, uint32_t count);
// Call from the main loop: runs the FFT and redraws when a row is due.
void Waterfall_Task(void);

#endif
