// On-board AM / USB / LSB demodulator -> DAC1 channel 2 (PA5, AUDIO_SIG).
#ifndef AUDIO_H
#define AUDIO_H

#include <stdint.h>

// The LO is tuned IF_OFFSET below the wanted frequency so the station sits
// clear of the DC spike / 1/f noise at 0 Hz. The DSP shifts it back.
// Must match if_offset in the GNU Radio flowgraph.
#define IF_OFFSET 7000

typedef enum { MODE_AM = 0, MODE_USB, MODE_LSB, MODE_COUNT } AudioMode;

// Configures DAC1 CH2 to be clocked by TIM6 TRGO (same 100 kHz trigger as the
// ADCs) and starts its circular DMA. Call before HAL_TIM_Base_Start(&htim6).
void Audio_Start(void);
// Call from the ADC DMA callbacks with each finished half of the ADC buffer:
// half = 0 for the first half, 1 for the second.
void Audio_Process(const uint32_t *raw, uint8_t half);
// Call from the main loop: restarts the DAC stream if it ever stalls
void Audio_Check(void);
extern volatile uint32_t audioRestarts;
void Audio_SetMode(AudioMode m);
// Test: replace the demodulated audio with a 1 kHz tone at half scale
void Audio_SetTestTone(uint8_t on);
AudioMode Audio_GetMode(void);
const char *Audio_ModeName(AudioMode m);

#endif
