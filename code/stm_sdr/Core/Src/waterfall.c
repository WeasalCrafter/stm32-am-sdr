#include "waterfall.h"
#include "st7735.h"
#include "main.h"
#include <math.h>

#define FFT_N       128                  // 100 kS/s / 128 = 781 Hz per bin
#define ROW_MS      50                   // one new row every 50 ms (20 rows/s)
#define RANGE_DB    30.0f                // dB span from noise floor to full colour
#define NLEVELS     16                   // 4-bit colour index

// Waterfall history, 4 bits per bin: 64 bytes x 100 rows = 6.4 KB.
// Stored at FFT resolution (128 wide) and stretched to 160 px when drawn.
static uint8_t wf[WF_ROWS][FFT_N / 2];
static uint8_t wfHead = 0;               // index of the newest row

static float re[FFT_N], im[FFT_N];       // filled by the ISR, FFT'd in place
static volatile uint8_t samplesReady = 0;
static float pwrAcc[FFT_N];              // power summed over several FFTs per row
static uint16_t nAcc = 0;
static float noiseFloor = 0;
static uint8_t floorValid = 0;
static uint32_t lastRow = 0;

#define RGB(r, g, b) (uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
// Weak -> strong: black, blue, cyan, green, yellow, orange, red, white
static const uint16_t palette[NLEVELS] = {
  RGB(0, 0, 0),     RGB(0, 0, 48),    RGB(0, 0, 96),    RGB(0, 0, 150),
  RGB(0, 0, 210),   RGB(0, 60, 255),  RGB(0, 130, 255), RGB(0, 200, 255),
  RGB(0, 255, 200), RGB(0, 255, 90),  RGB(120, 255, 0), RGB(220, 255, 0),
  RGB(255, 200, 0), RGB(255, 120, 0), RGB(255, 30, 0),  RGB(255, 255, 255),
};

// Hann window
static const float hann[FFT_N] = {
  0.000000f, 0.000612f, 0.002446f, 0.005497f, 0.009759f, 0.015220f, 0.021868f, 0.029685f,
  0.038654f, 0.048752f, 0.059954f, 0.072232f, 0.085558f, 0.099898f, 0.115217f, 0.131477f,
  0.148640f, 0.166662f, 0.185500f, 0.205108f, 0.225437f, 0.246438f, 0.268060f, 0.290249f,
  0.312952f, 0.336112f, 0.359673f, 0.383578f, 0.407768f, 0.432183f, 0.456764f, 0.481452f,
  0.506184f, 0.530901f, 0.555543f, 0.580049f, 0.604359f, 0.628414f, 0.652154f, 0.675522f,
  0.698460f, 0.720913f, 0.742825f, 0.764143f, 0.784815f, 0.804789f, 0.824018f, 0.842454f,
  0.860052f, 0.876768f, 0.892563f, 0.907397f, 0.921234f, 0.934040f, 0.945784f, 0.956437f,
  0.965973f, 0.974369f, 0.981603f, 0.987660f, 0.992523f, 0.996180f, 0.998624f, 0.999847f,
  0.999847f, 0.998624f, 0.996180f, 0.992523f, 0.987660f, 0.981603f, 0.974369f, 0.965973f,
  0.956437f, 0.945784f, 0.934040f, 0.921234f, 0.907397f, 0.892563f, 0.876768f, 0.860052f,
  0.842454f, 0.824018f, 0.804789f, 0.784815f, 0.764143f, 0.742825f, 0.720913f, 0.698460f,
  0.675522f, 0.652154f, 0.628414f, 0.604359f, 0.580049f, 0.555543f, 0.530901f, 0.506184f,
  0.481452f, 0.456764f, 0.432183f, 0.407768f, 0.383578f, 0.359673f, 0.336112f, 0.312952f,
  0.290249f, 0.268060f, 0.246438f, 0.225437f, 0.205108f, 0.185500f, 0.166662f, 0.148640f,
  0.131477f, 0.115217f, 0.099898f, 0.085558f, 0.072232f, 0.059954f, 0.048752f, 0.038654f,
  0.029685f, 0.021868f, 0.015220f, 0.009759f, 0.005497f, 0.002446f, 0.000612f, 0.000000f
};

void Waterfall_Init(void) {
  for (int r = 0; r < WF_ROWS; r++)
    for (int c = 0; c < FFT_N / 2; c++) wf[r][c] = 0;
  ST7735_FillRect(0, WF_Y, ST7735_WIDTH, WF_ROWS, ST7735_BLACK);
  lastRow = HAL_GetTick();
}

void Waterfall_PushSamples(const uint32_t *raw, uint32_t count) {
  if (samplesReady || count < FFT_N) return;   // main loop still busy with the last block
  for (int i = 0; i < FFT_N; i++) {
    uint32_t w = raw[i];
    re[i] =  ((float)(int32_t)(w & 0xFFFF) - 2048.0f) * (1.0f / 2048.0f);
    // Conjugate (I - jQ) like the GNU Radio source block, so the spectrum
    // is not mirrored: higher frequencies appear on the right.
    im[i] = -((float)(int32_t)(w >> 16)    - 2048.0f) * (1.0f / 2048.0f);
  }
  samplesReady = 1;
}

// In-place iterative radix-2 complex FFT
static void fft(float *xr, float *xi, int n) {
  for (int i = 1, j = 0; i < n; i++) {         // bit-reversal permutation
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = xr[i]; xr[i] = xr[j]; xr[j] = t;
      t = xi[i]; xi[i] = xi[j]; xi[j] = t;
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    float ang = -2.0f * 3.14159265f / (float)len;
    float wlr = cosf(ang), wli = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float wr = 1.0f, wi = 0.0f;
      for (int k = 0; k < len / 2; k++) {
        int a = i + k, b = a + len / 2;
        float tr = xr[b] * wr - xi[b] * wi;
        float ti = xr[b] * wi + xi[b] * wr;
        xr[b] = xr[a] - tr; xi[b] = xi[a] - ti;
        xr[a] += tr;        xi[a] += ti;
        float t = wr * wlr - wi * wli;
        wi = wr * wli + wi * wlr;
        wr = t;
      }
    }
  }
}

static void processBlock(void) {
  // Remove DC (ADC offset / LO leakage) so the centre column isn't a solid stripe
  float mr = 0, mi = 0;
  for (int i = 0; i < FFT_N; i++) { mr += re[i]; mi += im[i]; }
  mr /= FFT_N; mi /= FFT_N;
  for (int i = 0; i < FFT_N; i++) {
    re[i] = (re[i] - mr) * hann[i];
    im[i] = (im[i] - mi) * hann[i];
  }
  fft(re, im, FFT_N);
  for (int i = 0; i < FFT_N; i++) pwrAcc[i] += re[i] * re[i] + im[i] * im[i];
  nAcc++;
}

static void addRow(void) {
  float db[FFT_N];
  float mean = 0;
  for (int c = 0; c < FFT_N; c++) {
    int bin = (c + FFT_N / 2) % FFT_N;          // fftshift: 0 Hz in the middle
    db[c] = 10.0f * log10f(pwrAcc[bin] / nAcc + 1e-20f);
    pwrAcc[bin] = 0;
    mean += db[c];
  }
  nAcc = 0;
  mean /= FFT_N;

  // Noise floor estimate: average of the bins below the mean (ignores the
  // strong signals), smoothed so the colours don't pump.
  float nf = 0; int cnt = 0;
  for (int c = 0; c < FFT_N; c++) if (db[c] <= mean) { nf += db[c]; cnt++; }
  nf = cnt ? nf / cnt : mean;
  if (!floorValid) { noiseFloor = nf; floorValid = 1; }
  else noiseFloor += 0.05f * (nf - noiseFloor);

  wfHead = (wfHead + 1) % WF_ROWS;
  uint8_t *row = wf[wfHead];
  float base = noiseFloor + 2.0f;               // just above the floor stays black
  for (int c = 0; c < FFT_N; c++) {
    int lvl = (int)((db[c] - base) * (NLEVELS - 1) / RANGE_DB);
    if (lvl < 0) lvl = 0;
    if (lvl > NLEVELS - 1) lvl = NLEVELS - 1;
    if (c & 1) row[c / 2] = (row[c / 2] & 0x0F) | (lvl << 4);
    else       row[c / 2] = (row[c / 2] & 0xF0) | lvl;
  }
}

static void draw(void) {
  static uint8_t line[2 * ST7735_WIDTH];
  ST7735_StartWrite(0, WF_Y, ST7735_WIDTH, WF_ROWS);
  for (int r = 0; r < WF_ROWS; r++) {
    const uint8_t *row = wf[(wfHead + WF_ROWS - r) % WF_ROWS];   // newest at top
    for (int x = 0; x < ST7735_WIDTH; x++) {
      int c = x * FFT_N / ST7735_WIDTH;
      uint8_t lvl = (c & 1) ? (row[c / 2] >> 4) : (row[c / 2] & 0x0F);
      uint16_t col = palette[lvl];
      line[2 * x]     = col >> 8;
      line[2 * x + 1] = col & 0xFF;
    }
    ST7735_Write(line, sizeof line);
  }
  ST7735_EndWrite();
}

void Waterfall_Task(void) {
  if (samplesReady) {
    processBlock();
    samplesReady = 0;                           // let the ISR grab the next block
  }
  if (nAcc && HAL_GetTick() - lastRow >= ROW_MS) {
    lastRow = HAL_GetTick();
    addRow();
    draw();
  }
}
