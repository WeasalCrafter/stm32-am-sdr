// On-board demodulator. Runs inside the ADC DMA interrupt, one 256-sample
// block (2.56 ms) at a time, and writes 256 DAC samples for the half of the
// DAC buffer that has just finished playing.
//
//  ADC I/Q 100 kS/s -> DC removal -> NCO shift by -IF_OFFSET -> FIR + decimate /4
//  -> 25 kS/s complex baseband -> channel filter + demod (AM / USB / LSB)
//  -> AGC -> interpolate x4 -> DAC at 100 kS/s (clocked by TIM6, like the ADC)
//
// The DAC and ADC share the TIM6 trigger, so they can never drift apart and the
// audio buffer can never under- or overflow.

#pragma GCC optimize("O2")   // DSP inner loops: much faster than the Debug -O0

#include "audio.h"
#include "main.h"
#include "dac.h"
#include <math.h>

#define BLOCK      256                 // ADC pairs per half buffer (IQ_BLOCK in main.c)
#define DECIM      4                   // 100 kS/s -> 25 kS/s
#define DEC_N      24                  // decimation FIR taps
#define CH_N       63                  // channel FIR taps
#define DAC_MID    2048
#define DAC_AMP    1800.0f             // full-scale audio swing in DAC counts

// ---- Filter tables (generated with scipy, see notes at the bottom) ----
static const float ncoCos[100] = {
  +1.00000000e+00f, +9.04827052e-01f, +6.37423990e-01f, +2.48689887e-01f, -1.87381315e-01f, -5.87785252e-01f,
  -8.76306680e-01f, -9.98026728e-01f, -9.29776486e-01f, -6.84547106e-01f, -3.09016994e-01f, +1.25333234e-01f,
  +5.35826795e-01f, +8.44327926e-01f, +9.92114701e-01f, +9.51056516e-01f, +7.28968627e-01f, +3.68124553e-01f,
  -6.27905195e-02f, -4.81753674e-01f, -8.09016994e-01f, -9.82287251e-01f, -9.68583161e-01f, -7.70513243e-01f,
  -4.25779292e-01f, -2.20498322e-15f, +4.25779292e-01f, +7.70513243e-01f, +9.68583161e-01f, +9.82287251e-01f,
  +8.09016994e-01f, +4.81753674e-01f, +6.27905195e-02f, -3.68124553e-01f, -7.28968627e-01f, -9.51056516e-01f,
  -9.92114701e-01f, -8.44327926e-01f, -5.35826795e-01f, -1.25333234e-01f, +3.09016994e-01f, +6.84547106e-01f,
  +9.29776486e-01f, +9.98026728e-01f, +8.76306680e-01f, +5.87785252e-01f, +1.87381315e-01f, -2.48689887e-01f,
  -6.37423990e-01f, -9.04827052e-01f, -1.00000000e+00f, -9.04827052e-01f, -6.37423990e-01f, -2.48689887e-01f,
  +1.87381315e-01f, +5.87785252e-01f, +8.76306680e-01f, +9.98026728e-01f, +9.29776486e-01f, +6.84547106e-01f,
  +3.09016994e-01f, -1.25333234e-01f, -5.35826795e-01f, -8.44327926e-01f, -9.92114701e-01f, -9.51056516e-01f,
  -7.28968627e-01f, -3.68124553e-01f, +6.27905195e-02f, +4.81753674e-01f, +8.09016994e-01f, +9.82287251e-01f,
  +9.68583161e-01f, +7.70513243e-01f, +4.25779292e-01f, +6.61494966e-15f, -4.25779292e-01f, -7.70513243e-01f,
  -9.68583161e-01f, -9.82287251e-01f, -8.09016994e-01f, -4.81753674e-01f, -6.27905195e-02f, +3.68124553e-01f,
  +7.28968627e-01f, +9.51056516e-01f, +9.92114701e-01f, +8.44327926e-01f, +5.35826795e-01f, +1.25333234e-01f,
  -3.09016994e-01f, -6.84547106e-01f, -9.29776486e-01f, -9.98026728e-01f, -8.76306680e-01f, -5.87785252e-01f,
  -1.87381315e-01f, +2.48689887e-01f, +6.37423990e-01f, +9.04827052e-01f,
};

static const float ncoSin[100] = {
  -0.00000000e+00f, -4.25779292e-01f, -7.70513243e-01f, -9.68583161e-01f, -9.82287251e-01f, -8.09016994e-01f,
  -4.81753674e-01f, -6.27905195e-02f, +3.68124553e-01f, +7.28968627e-01f, +9.51056516e-01f, +9.92114701e-01f,
  +8.44327926e-01f, +5.35826795e-01f, +1.25333234e-01f, -3.09016994e-01f, -6.84547106e-01f, -9.29776486e-01f,
  -9.98026728e-01f, -8.76306680e-01f, -5.87785252e-01f, -1.87381315e-01f, +2.48689887e-01f, +6.37423990e-01f,
  +9.04827052e-01f, +1.00000000e+00f, +9.04827052e-01f, +6.37423990e-01f, +2.48689887e-01f, -1.87381315e-01f,
  -5.87785252e-01f, -8.76306680e-01f, -9.98026728e-01f, -9.29776486e-01f, -6.84547106e-01f, -3.09016994e-01f,
  +1.25333234e-01f, +5.35826795e-01f, +8.44327926e-01f, +9.92114701e-01f, +9.51056516e-01f, +7.28968627e-01f,
  +3.68124553e-01f, -6.27905195e-02f, -4.81753674e-01f, -8.09016994e-01f, -9.82287251e-01f, -9.68583161e-01f,
  -7.70513243e-01f, -4.25779292e-01f, -4.40996644e-15f, +4.25779292e-01f, +7.70513243e-01f, +9.68583161e-01f,
  +9.82287251e-01f, +8.09016994e-01f, +4.81753674e-01f, +6.27905195e-02f, -3.68124553e-01f, -7.28968627e-01f,
  -9.51056516e-01f, -9.92114701e-01f, -8.44327926e-01f, -5.35826795e-01f, -1.25333234e-01f, +3.09016994e-01f,
  +6.84547106e-01f, +9.29776486e-01f, +9.98026728e-01f, +8.76306680e-01f, +5.87785252e-01f, +1.87381315e-01f,
  -2.48689887e-01f, -6.37423990e-01f, -9.04827052e-01f, -1.00000000e+00f, -9.04827052e-01f, -6.37423990e-01f,
  -2.48689887e-01f, +1.87381315e-01f, +5.87785252e-01f, +8.76306680e-01f, +9.98026728e-01f, +9.29776486e-01f,
  +6.84547106e-01f, +3.09016994e-01f, -1.25333234e-01f, -5.35826795e-01f, -8.44327926e-01f, -9.92114701e-01f,
  -9.51056516e-01f, -7.28968627e-01f, -3.68124553e-01f, +6.27905195e-02f, +4.81753674e-01f, +8.09016994e-01f,
  +9.82287251e-01f, +9.68583161e-01f, +7.70513243e-01f, +4.25779292e-01f,
};

static const float decimTaps[24] = {
  +2.19655866e-03f, +2.42478053e-03f, +1.36889193e-03f, -3.34944800e-03f, -1.23727309e-02f, -2.12576830e-02f,
  -2.01951962e-02f, +1.53651100e-03f, +4.82573805e-02f, +1.12375348e-01f, +1.75065997e-01f, +2.13949590e-01f,
  +2.13949590e-01f, +1.75065997e-01f, +1.12375348e-01f, +4.82573805e-02f, +1.53651100e-03f, -2.01951962e-02f,
  -2.12576830e-02f, -1.23727309e-02f, -3.34944800e-03f, +1.36889193e-03f, +2.42478053e-03f, +2.19655866e-03f,
};

static const float amTaps[63] = {
  -7.35604544e-05f, +1.53789056e-04f, +3.97929673e-04f, +1.46521558e-04f, -6.32199282e-04f, -1.00099249e-03f,
  +1.60299287e-18f, +1.69501528e-03f, +1.82789345e-03f, -7.36499135e-04f, -3.58739911e-03f, -2.61942866e-03f,
  +2.59596668e-03f, +6.45180897e-03f, +2.83572577e-03f, -6.24771104e-03f, -1.02359686e-02f, -1.58486688e-03f,
  +1.25113561e-02f, +1.46400108e-02f, -2.54262985e-03f, -2.26073311e-02f, -1.91323759e-02f, +1.21700520e-02f,
  +3.94000180e-02f, +2.30428213e-02f, -3.48269234e-02f, -7.46595921e-02f, -2.57130482e-02f, +1.21218908e-01f,
  +2.87144822e-01f, +3.59935774e-01f, +2.87144822e-01f, +1.21218908e-01f, -2.57130482e-02f, -7.46595921e-02f,
  -3.48269234e-02f, +2.30428213e-02f, +3.94000180e-02f, +1.21700520e-02f, -1.91323759e-02f, -2.26073311e-02f,
  -2.54262985e-03f, +1.46400108e-02f, +1.25113561e-02f, -1.58486688e-03f, -1.02359686e-02f, -6.24771104e-03f,
  +2.83572577e-03f, +6.45180897e-03f, +2.59596668e-03f, -2.61942866e-03f, -3.58739911e-03f, -7.36499135e-04f,
  +1.82789345e-03f, +1.69501528e-03f, +1.60299287e-18f, -1.00099249e-03f, -6.32199282e-04f, +1.46521558e-04f,
  +3.97929673e-04f, +1.53789056e-04f, -7.35604544e-05f,
};

static const float ssbTapsRe[63] = {
  -1.18349252e-04f, -2.29192399e-04f, -2.80118583e-04f, -2.00959861e-04f, -3.17796236e-05f, +3.40618730e-05f,
  -2.64040319e-04f, -1.05028375e-03f, -2.12012121e-03f, -2.94025121e-03f, -2.93459422e-03f, -1.94361662e-03f,
  -5.49836226e-04f, +5.28003805e-05f, -1.27360826e-03f, -4.71942512e-03f, -9.01128298e-03f, -1.17943230e-02f,
  -1.09427464e-02f, -6.16080385e-03f, +1.69702512e-04f, +3.72403076e-03f, +5.35251360e-04f, -1.02024604e-02f,
  -2.44869508e-02f, -3.43359108e-02f, -3.11709711e-02f, -1.03284615e-02f, +2.56313566e-02f, +6.68058557e-02f,
  +9.94918974e-02f, +1.11926135e-01f, +9.94918974e-02f, +6.68058557e-02f, +2.56313566e-02f, -1.03284615e-02f,
  -3.11709711e-02f, -3.43359108e-02f, -2.44869508e-02f, -1.02024604e-02f, +5.35251360e-04f, +3.72403076e-03f,
  +1.69702512e-04f, -6.16080385e-03f, -1.09427464e-02f, -1.17943230e-02f, -9.01128298e-03f, -4.71942512e-03f,
  -1.27360826e-03f, +5.28003805e-05f, -5.49836226e-04f, -1.94361662e-03f, -2.93459422e-03f, -2.94025121e-03f,
  -2.12012121e-03f, -1.05028375e-03f, -2.64040319e-04f, +3.40618730e-05f, -3.17796236e-05f, -2.00959861e-04f,
  -2.80118583e-04f, -2.29192399e-04f, -1.18349252e-04f,
};

static const float ssbTapsIm[63] = {
  +9.54276183e-05f, +5.88466061e-05f, -4.97958432e-05f, -1.38425959e-04f, -5.29739116e-05f, +2.99887883e-04f,
  +8.12632544e-04f, +1.14698713e-03f, +9.01685390e-04f, -7.39121359e-05f, -1.42622850e-03f, -2.34942890e-03f,
  -2.03495910e-03f, -3.20328956e-04f, +1.89962313e-03f, +2.91250108e-03f, +1.13838978e-03f, -3.66900664e-03f,
  -9.77020640e-03f, -1.39948654e-02f, -1.35037860e-02f, -7.91396822e-03f, -4.54247472e-04f, +2.89469981e-03f,
  -3.72079110e-03f, -2.24003814e-02f, -4.91175910e-02f, -7.42428415e-02f, -8.61984330e-02f, -7.67430735e-02f,
  -4.52991345e-02f, +0.00000000e+00f, +4.52991345e-02f, +7.67430735e-02f, +8.61984330e-02f, +7.42428415e-02f,
  +4.91175910e-02f, +2.24003814e-02f, +3.72079110e-03f, -2.89469981e-03f, +4.54247472e-04f, +7.91396822e-03f,
  +1.35037860e-02f, +1.39948654e-02f, +9.77020640e-03f, +3.66900664e-03f, -1.13838978e-03f, -2.91250108e-03f,
  -1.89962313e-03f, +3.20328956e-04f, +2.03495910e-03f, +2.34942890e-03f, +1.42622850e-03f, +7.39121359e-05f,
  -9.01685390e-04f, -1.14698713e-03f, -8.12632544e-04f, -2.99887883e-04f, +5.29739116e-05f, +1.38425959e-04f,
  +4.97958432e-05f, -5.88466061e-05f, -9.54276183e-05f,
};

static uint16_t dacBuf[2 * BLOCK];     // circular DMA buffer, read by DAC at 100 kHz
static DMA_HandleTypeDef hdmaDac;

static float decRe[DEC_N], decIm[DEC_N];
static float chRe[CH_N], chIm[CH_N];
static uint8_t decPos, chPos, decPhase, ncoIdx;
static float dcI, dcQ;                 // slow ADC offset trackers
static float carrier;                  // AM: average envelope = carrier level
static float agcPeak;                  // SSB: peak level
static float lastOut;                  // previous audio sample, for interpolation

static volatile AudioMode mode = MODE_AM;
static volatile uint8_t modeChanged = 0;
static volatile uint8_t testTone = 0;
static uint8_t tonePhase;              // 0..24: 1 kHz at 25 kS/s

static const char *const modeNames[MODE_COUNT] = { "AM", "USB", "LSB" };

void Audio_SetMode(AudioMode m) { mode = m; modeChanged = 1; }
void Audio_SetTestTone(uint8_t on) { testTone = on; }
AudioMode Audio_GetMode(void) { return mode; }
const char *Audio_ModeName(AudioMode m) { return m < MODE_COUNT ? modeNames[m] : "?"; }

void Audio_Start(void) {
  for (int i = 0; i < 2 * BLOCK; i++) dacBuf[i] = DAC_MID;

  // DAC1 CH2: same settings as CubeMX, but triggered by TIM6 TRGO
  DAC_ChannelConfTypeDef c = {0};
  c.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  c.DAC_DMADoubleDataMode = DISABLE;
  c.DAC_SignedFormat = DISABLE;
  c.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  c.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  c.DAC_Trigger2 = DAC_TRIGGER_NONE;
  c.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  c.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  c.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &c, DAC_CHANNEL_2) != HAL_OK) Error_Handler();

  // DMA1 channel 2: memory -> DAC, circular. No interrupt needed: the ADC
  // callbacks tell us which half is free, because both run off TIM6.
  hdmaDac.Instance = DMA1_Channel2;
  hdmaDac.Init.Request = DMA_REQUEST_DAC1_CHANNEL2;
  hdmaDac.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdmaDac.Init.PeriphInc = DMA_PINC_DISABLE;
  hdmaDac.Init.MemInc = DMA_MINC_ENABLE;
  // DAC registers only accept 32-bit writes. The DMA reads each 16-bit sample
  // from RAM and writes it zero-extended as a word.
  hdmaDac.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdmaDac.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdmaDac.Init.Mode = DMA_CIRCULAR;
  hdmaDac.Init.Priority = DMA_PRIORITY_MEDIUM;
  if (HAL_DMA_Init(&hdmaDac) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&hdac1, DMA_Handle2, hdmaDac);

  if (HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_2, (uint32_t *)dacBuf, 2 * BLOCK,
                        DAC_ALIGN_12B_R) != HAL_OK) Error_Handler();
}

// Restarts the DAC stream if it stalled (DMA error or DAC underrun).
volatile uint32_t audioRestarts = 0;   // watch this in the debugger
void Audio_Check(void) {
  uint8_t udr = (DAC1->SR & DAC_SR_DMAUDR2) != 0;
  uint8_t off = (hdmaDac.Instance->CCR & DMA_CCR_EN) == 0;
  if (!udr && !off) return;
  audioRestarts++;
  HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_2);
  DAC1->SR = DAC_SR_DMAUDR2;           // write 1 to clear
  hdac1.State = HAL_DAC_STATE_READY;
  HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_2, (uint32_t *)dacBuf, 2 * BLOCK, DAC_ALIGN_12B_R);
}

static void resetState(void) {
  for (int i = 0; i < DEC_N; i++) decRe[i] = decIm[i] = 0;
  for (int i = 0; i < CH_N; i++)  chRe[i] = chIm[i] = 0;
  carrier = 0;
  agcPeak = 0;
  lastOut = 0;
}

// y = sum h[k] * x[n-k], with x[n] stored at buf[pos] in a circular buffer
static inline float fir(const float *h, const float *buf, int pos, int n) {
  float acc = 0;
  int k = 0;
  for (int i = pos; i >= 0; i--) acc += h[k++] * buf[i];
  for (int i = n - 1; i > pos; i--) acc += h[k++] * buf[i];
  return acc;
}

// One 25 kS/s complex baseband sample in, one audio sample (about -1..1) out
static float demod(float xr, float xi, AudioMode m) {
  if (++chPos >= CH_N) chPos = 0;
  chRe[chPos] = xr;
  chIm[chPos] = xi;

  if (m == MODE_AM) {
    float yr = fir(amTaps, chRe, chPos, CH_N);
    float yi = fir(amTaps, chIm, chPos, CH_N);
    float env = sqrtf(yr * yr + yi * yi);
    carrier += 0.0005f * (env - carrier);             // ~80 ms average
    // Dividing by the carrier is the AGC: 100% modulation -> +-1
    return (env - carrier) / (carrier + 1.0f);
  }

  // SSB: complex band-pass +300..+3000 Hz (USB) or its mirror (LSB), keep the real part
  float a = fir(ssbTapsRe, chRe, chPos, CH_N);
  float b = fir(ssbTapsIm, chIm, chPos, CH_N);
  float y = (m == MODE_USB) ? (a - b) : (a + b);
  float mag = fabsf(y);
  if (mag > agcPeak) agcPeak += 0.05f * (mag - agcPeak);   // fast attack
  else               agcPeak *= 0.99996f;                 // ~1 s release
  float ref = agcPeak > 2.0f ? agcPeak : 2.0f;            // don't blow up pure noise
  return 0.7f * y / ref;
}

void Audio_Process(const uint32_t *raw, uint8_t half) {
  if (modeChanged) { modeChanged = 0; resetState(); }
  AudioMode m = mode;
  uint16_t *out = &dacBuf[half ? BLOCK : 0];
  int o = 0;

  for (int i = 0; i < BLOCK; i++) {
    uint32_t w = raw[i];
    float fi =  ((float)(int32_t)(w & 0xFFFF) - 2048.0f);
    float fq = -((float)(int32_t)(w >> 16)    - 2048.0f);   // conjugate, same as GNU Radio
    dcI += 0.0002f * (fi - dcI);  fi -= dcI;
    dcQ += 0.0002f * (fq - dcQ);  fq -= dcQ;

    // Shift down by IF_OFFSET so the wanted station lands on 0 Hz
    float c = ncoCos[ncoIdx], s = ncoSin[ncoIdx];
    if (++ncoIdx >= 100) ncoIdx = 0;
    if (++decPos >= DEC_N) decPos = 0;
    decRe[decPos] = fi * c - fq * s;
    decIm[decPos] = fi * s + fq * c;

    if (++decPhase < DECIM) continue;
    decPhase = 0;
    float zr = fir(decimTaps, decRe, decPos, DEC_N);
    float zi = fir(decimTaps, decIm, decPos, DEC_N);

    float a = demod(zr, zi, m);
    if (testTone) {
      a = 0.5f * sinf(2.0f * 3.14159265f * (float)tonePhase / 25.0f);
      if (++tonePhase >= 25) tonePhase = 0;
    }
    if (a > 1.0f) a = 1.0f;
    if (a < -1.0f) a = -1.0f;

    // Linear interpolation 25 kS/s -> 100 kS/s for the DAC
    for (int j = 1; j <= DECIM; j++) {
      float v = lastOut + (a - lastOut) * (float)j / DECIM;
      out[o++] = (uint16_t)(DAC_MID + (int32_t)(v * DAC_AMP));
    }
    lastOut = a;
  }
}

// Filter design (Python / scipy):
//   decimTaps = firwin(24, 11000, fs=100000, window='hamming')       -52 dB at 20.5 kHz
//   amTaps    = firwin(63, 4500, fs=25000, window=('kaiser', 6))      +-4.5 kHz
//   lp        = firwin(63, 1400, fs=25000, window=('kaiser', 6))
//   ssbTaps   = lp * exp(j*2*pi*1700*k/25000), k centred              +300..+3000 Hz
//   nco       = exp(-j*2*pi*7000*n/100000), n = 0..99 (exactly periodic)
