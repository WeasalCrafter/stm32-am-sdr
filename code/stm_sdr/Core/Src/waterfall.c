#include "waterfall.h"
#include "st7735.h"
#include "audio.h"                       // IF_OFFSET
#include "main.h"
#include <math.h>

#define FS          100000               // complex I/Q sample rate, Hz
#define FFT_N       128                  // 100 kS/s / 128 = 781 Hz per bin
#define ROW_MS      50                   // one new row every 50 ms (20 rows/s)
#define RANGE_DB    30.0f                // dB span from noise floor to full colour
#define NLEVELS     16                   // 4-bit colour index

// ---- dBm calibration ----
// FFT dB of a full-scale complex tone (amplitude 1 after normalising, Hann
// window: |X| = N * 0.5 = 64 -> 36.1 dB). Subtracting it gives dBFS.
#define DBFS_REF      36.1f
// Full scale on the ADC = 1.65 V peak sine = +14.3 dBm referenced to 50 ohms.
#define DBM_AT_FS     14.3f
// Gain from the antenna input to the ADC (mixer + op-amps). Unknown until
// calibrated: feed a known-level signal (e.g. -60 dBm from a signal
// generator), read the scale, and set this to (reading - actual).
// With 0 the scale shows dBm at the ADC input, not at the antenna.
#define FRONTEND_GAIN_DB 0.0f
#define DB_TO_DBM(d)  ((d) - DBFS_REF + DBM_AT_FS - FRONTEND_GAIN_DB)

// ---- Scale geometry ----
#define LVL_PX      6                    // colour bar: 16 levels x 6 px = 96 px
#define BAR_X       25
#define BAR_W       5
#define BAR_BOT     (WF_Y + WF_ROWS - 2) // bottom of the bar (exclusive)
#define BAR_TOP     (BAR_BOT - NLEVELS * LVL_PX)
#define AXIS_Y      (WF_Y + WF_ROWS + 1) // tick marks under the waterfall
#define AXIS_TXT_Y  (AXIS_Y + 4)         // bottom-row labels

// Waterfall history, 4 bits per bin: 64 bytes x 100 rows = 6.4 KB.
// Stored at FFT resolution, drawn 1:1 (WF_W == FFT_N).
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

// Signed integer to text, with optional leading '+' and suffix. Returns length.
static int fmtInt(char *buf, int32_t v, int plus, const char *suffix) {
  char tmp[12]; int n = 0, len = 0;
  uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
  do { tmp[n++] = '0' + u % 10; u /= 10; } while (u);
  if (v < 0) buf[len++] = '-';
  else if (plus && v > 0) buf[len++] = '+';
  while (n) buf[len++] = tmp[--n];
  while (*suffix) buf[len++] = *suffix++;
  buf[len] = 0;
  return len;
}

// Pixel x of a frequency offset (Hz) from the LO, i.e. from the waterfall centre
static int xOfHz(int32_t hz) {
  return WF_X + WF_W / 2 + hz * WF_W / FS;
}

// Solid triangle, ARROW_H rows tall: 1 px wide at the tip, 2*ARROW_H-1 at the base.
// dir = +1 points down (base above the tip), -1 points up (base below the tip).
#define ARROW_H   5
#define ARROW_GAP 1
static void drawArrow(int x, int tipY, int dir) {
  for (int i = 0; i < ARROW_H; i++)
    ST7735_FillRect(x - i, tipY - dir * i, 2 * i + 1, 1, ST7735_YELLOW);
}

// Static parts: colour bar, bottom axis ticks and labels, tuned-station marker.
static void drawFrame(void) {
  // Colour bar, strongest at the top, with a gray outline so black shows
  for (int k = 0; k < NLEVELS; k++)
    ST7735_FillRect(BAR_X, BAR_BOT - (k + 1) * LVL_PX, BAR_W, LVL_PX, palette[k]);
  ST7735_FillRect(BAR_X - 1, BAR_TOP - 1, BAR_W + 2, 1, ST7735_GRAY);
  ST7735_FillRect(BAR_X - 1, BAR_BOT,     BAR_W + 2, 1, ST7735_GRAY);
  ST7735_FillRect(BAR_X - 1, BAR_TOP,     1, BAR_BOT - BAR_TOP, ST7735_GRAY);
  ST7735_FillRect(BAR_X + BAR_W, BAR_TOP, 1, BAR_BOT - BAR_TOP, ST7735_GRAY);
  ST7735_DrawString(0, AXIS_TXT_Y, "dBm", ST7735_GRAY, ST7735_BLACK, 1);

  // Bottom axis: offsets from the tuned frequency, which sits IF_OFFSET
  // right of the LO (centre). Left edge = -(FS/2 + IF_OFFSET), right = FS/2 - IF_OFFSET.
  int tuneX = xOfHz(IF_OFFSET);
  ST7735_FillRect(WF_X, AXIS_Y, WF_W, 1, ST7735_GRAY);
  ST7735_FillRect(WF_X,            AXIS_Y, 1, 3, ST7735_GRAY);
  ST7735_FillRect(WF_X + WF_W - 1, AXIS_Y, 1, 3, ST7735_GRAY);
  // Tuned-station markers: arrows pointing at the waterfall from above and below
  // ARROW_GAP blank rows between each tip and the waterfall so the tips don't
  // look like they touch it. Both arrows sit in empty columns (no text at x = tuneX +/- 4).
  drawArrow(tuneX, WF_Y - 1 - ARROW_GAP, +1);           // above, points down
  drawArrow(tuneX, WF_Y + WF_ROWS + ARROW_GAP, -1);     // below, points up

  char buf[16];
  fmtInt(buf, -(FS / 2 + IF_OFFSET), 1, "Hz");
  ST7735_DrawString(WF_X, AXIS_TXT_Y, buf, ST7735_GRAY, ST7735_BLACK, 1);
  int n = fmtInt(buf, FS / 2 - IF_OFFSET, 1, "Hz");
  ST7735_DrawString(WF_X + WF_W - n * 6, AXIS_TXT_Y, buf, ST7735_GRAY, ST7735_BLACK, 1);
}

// dBm labels beside the bar: 0, 10, 20, 30 dB above the colour base.
// The base follows the noise floor, so this redraws when it moves.
static void drawScaleLabels(int32_t baseDbm) {
  ST7735_FillRect(0, BAR_TOP - 4, BAR_X - 1, BAR_BOT - BAR_TOP + 8, ST7735_BLACK);
  for (int d = 0; d <= 30; d += 10) {
    char buf[8];
    int n = fmtInt(buf, baseDbm + d, 0, "");
    int y = BAR_BOT - d * LVL_PX * (NLEVELS - 1) / (int)RANGE_DB - 4;   // centre text on the level edge
    ST7735_DrawString(BAR_X - 2 - n * 6, y, buf, ST7735_WHITE, ST7735_BLACK, 1);
  }
}

void Waterfall_Init(void) {
  for (int r = 0; r < WF_ROWS; r++)
    for (int c = 0; c < FFT_N / 2; c++) wf[r][c] = 0;
  ST7735_FillRect(0, WF_Y, ST7735_WIDTH, ST7735_HEIGHT - WF_Y, ST7735_BLACK);
  drawFrame();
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

  // Keep the dBm labels in step with the moving base; redraw only on a
  // >= 2 dB change so they don't flicker every row.
  static int32_t shownBase = 0x7FFFFFFF;
  int32_t baseDbm = (int32_t)lroundf(DB_TO_DBM(base));
  if (baseDbm - shownBase >= 2 || shownBase - baseDbm >= 2) {
    shownBase = baseDbm;
    drawScaleLabels(baseDbm);
  }

  for (int c = 0; c < FFT_N; c++) {
    int lvl = (int)((db[c] - base) * (NLEVELS - 1) / RANGE_DB);
    if (lvl < 0) lvl = 0;
    if (lvl > NLEVELS - 1) lvl = NLEVELS - 1;
    if (c & 1) row[c / 2] = (row[c / 2] & 0x0F) | (lvl << 4);
    else       row[c / 2] = (row[c / 2] & 0xF0) | lvl;
  }
}

static void draw(void) {
  static uint8_t line[2 * WF_W];
  ST7735_StartWrite(WF_X, WF_Y, WF_W, WF_ROWS);
  for (int r = 0; r < WF_ROWS; r++) {
    const uint8_t *row = wf[(wfHead + WF_ROWS - r) % WF_ROWS];   // newest at top
    for (int x = 0; x < WF_W; x++) {
      int c = x * FFT_N / WF_W;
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
