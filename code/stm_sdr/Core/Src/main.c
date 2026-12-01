/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "si5351.h"
#include "usbd_cdc_if.h"
#include "st7735.h"
#include "waterfall.h"
#include "audio.h"
#include "settings.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// All frequencies in this file are the RF (received) frequency.
// The Si5351 CLK0 runs at LO_MULT x RF and the 74LVC2G74 Johnson counter
// divides it by 4 into the 0/90 degree CLK_I / CLK_Q for the Tayloe detector.
#define LO_MULT  4
#define FREQ_MIN 500000      // 0.5 MHz RF -> 2 MHz on CLK0
#define FREQ_MAX 30000000    // 30 MHz RF  -> 120 MHz on CLK0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int32_t freq = 10000000;
volatile int32_t hostFreqRequest = 0;         // set by USB "F<hz>" command, applied in main loop

// ---- I/Q streaming ----
// TIM6 TRGO (100 kHz) triggers ADC1 (I, PA3) + ADC2 (Q, PA4) in dual simultaneous
// mode. Each DMA word holds one sample pair: bits 15:0 = ADC1 = I, bits 31:16 = ADC2 = Q.
// The DMA buffer is circular; each half (IQ_BLOCK pairs) is converted to
// interleaved signed 16-bit I,Q,I,Q... and sent over USB CDC.
#define IQ_BLOCK 256                          // pairs per half buffer = 2.56 ms @ 100 kS/s
static uint32_t adcBuf[2 * IQ_BLOCK];         // written by DMA
static int16_t  txBuf[2][2 * IQ_BLOCK];       // ping-pong USB buffers (1024 bytes each)
static uint8_t  txIdx = 0;
volatile uint32_t iqDropped = 0;              // blocks dropped because USB was busy / not open
extern USBD_HandleTypeDef hUsbDeviceFS;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// PI3B3253 truth table (S1 S0): 00->I0, 01->I1, 10->I2, 11->I3
// Select_BPF_0 (PB0) -> S0, Select_BPF_1 (PB1) -> S1
// I0: 0.5-1.8 MHz, I1: 1.8-4.2 MHz, I2: 4.2-10.5 MHz, I3: 10.5-30 MHz
// Returns the selected bank (0-3 = I0-I3)
uint8_t setBPF(int32_t f) {
  uint8_t bank;
  if      (f < 1800000)  bank = 0;   // I0: 0.5-1.8 MHz
  else if (f < 4200000)  bank = 1;   // I1: 1.8-4.2 MHz
  else if (f < 10500000) bank = 2;   // I2: 4.2-10.5 MHz
  else                   bank = 3;   // I3: 10.5-30 MHz
  GPIO_PinState s0 = (bank & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET;
  GPIO_PinState s1 = (bank & 2) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  HAL_GPIO_WritePin(SELECT_BPF_0_GPIO_Port, SELECT_BPF_0_Pin, s0);   // PB0 -> S0
  HAL_GPIO_WritePin(SELECT_BPF_1_GPIO_Port, SELECT_BPF_1_Pin, s1);   // PB1 -> S1

  // LEDs mirror the select lines: on = that bit is high
  HAL_GPIO_WritePin(LED_RED_GPIO_Port,  LED_RED_Pin,  s0);           // PB5 shows Select_BPF_0
  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, s1);           // PB9 shows Select_BPF_1
  return bank;
}

// f = RF frequency you want to hear. Only CLK0 is used; the flip-flops make
// the I/Q phases. The LO sits IF_OFFSET below f (see audio.h).
void setFreq(int32_t f) {
  si5351PLLConfig_t pll_conf;
  si5351OutputConfig_t out_conf;

  si5351_Calc((f - IF_OFFSET) * LO_MULT, &pll_conf, &out_conf);
  si5351_SetupPLL(SI5351_PLL_A, &pll_conf);
  si5351_SetupOutput(0, SI5351_PLL_A, SI5351_DRIVE_STRENGTH_4MA, &out_conf, 0);
}

// ---- Display: frequency (left) + mode (right) on top; dBm scale + waterfall
// in the middle; frequency-offset axis at the bottom (see waterfall.c) ----
#define FREQ_Y   3

static void displayMode(void) {
  // Right-aligned, padded to 3 chars so "AM" fully overwrites "USB"
  const char *n = Audio_ModeName(Audio_GetMode());
  char buf[4] = "   ";
  for (int i = 0; n[i] && i < 3; i++) buf[i] = n[i];
  ST7735_DrawString(ST7735_WIDTH - 4 - 3 * 6, FREQ_Y, buf, ST7735_YELLOW, ST7735_BLACK, 1);
}

static void displayInit(void) {
  ST7735_Init();
  ST7735_FillScreen(ST7735_BLACK);
  Waterfall_Init();   // waterfall, dBm scale, frequency axis and tuned-station marker
  displayMode();
}

// "10,000,000 Hz", right-justified in 13 chars so old digits are always overwritten
static void displayUpdate(int32_t f) {
  char buf[14];
  for (int i = 0; i < 10; i++) buf[i] = ' ';
  buf[10] = ' '; buf[11] = 'H'; buf[12] = 'z'; buf[13] = 0;
  int pos = 9, digits = 0;
  do {
    if (digits && digits % 3 == 0) buf[pos--] = ',';
    buf[pos--] = '0' + f % 10;
    f /= 10;
    digits++;
  } while (f > 0 && pos >= 0);
  ST7735_DrawString(4, FREQ_Y, buf, ST7735_WHITE, ST7735_BLACK, 1);
}

// Retune everything for a new RF frequency and show it on the screen
static void tune(int32_t f) {
  setFreq(f);
  setBPF(f);
  displayUpdate(f);
}

// Called from the DMA interrupt for each finished half of adcBuf.
// DMA1_Channel1 and USB_LP share priority 0, so this never preempts the USB stack.
static void sendIQ(const uint32_t *src) {
  Waterfall_PushSamples(src, IQ_BLOCK);   // grabs a copy only when the waterfall wants one

  int16_t *dst = txBuf[txIdx];
  for (int i = 0; i < IQ_BLOCK; i++) {
    uint32_t w = src[i];
    // 12-bit samples centered on 1.65 V (~2048) -> signed, scaled to full int16 range
    dst[2 * i]     = (int16_t)(((int32_t)(w & 0xFFFF) - 2048) << 4);   // I
    dst[2 * i + 1] = (int16_t)(((int32_t)(w >> 16)    - 2048) << 4);   // Q
  }

  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL) {
    iqDropped++;
    return;
  }
  if (CDC_Transmit_FS((uint8_t *)dst, sizeof(txBuf[0])) == USBD_OK) {
    txIdx ^= 1;          // USB now owns this buffer; fill the other one next time
  } else {
    iqDropped++;         // host not reading fast enough (or port not open): drop whole block
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc->Instance == ADC1) {
    Audio_Process(&adcBuf[0], 0);   // first: it has a deadline (DAC plays this half next)
    sendIQ(&adcBuf[0]);
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc->Instance == ADC1) {
    Audio_Process(&adcBuf[IQ_BLOCK], 1);
    sendIQ(&adcBuf[IQ_BLOCK]);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_DAC1_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USB_Device_Init();
  MX_TIM6_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  // Backlight on. CubeMX currently starts PA8 low (= backlight off); setting
  // "GPIO output level = High" on PA8 in CubeMX makes this line redundant.
  HAL_GPIO_WritePin(TFT_LITE_GPIO_Port, TFT_LITE_Pin, GPIO_PIN_SET);
  displayInit();
  // Crystal correction in units of 0.01 ppm (si5351_Calc does Fclk -= Fclk/1e8 * correction).
  // Measured 2026-12-01 against WWV 2.5/5/10 MHz: the 27 MHz crystal runs -14.95 ppm low
  // (about 26.999596 MHz), so correction = -14.95 ppm / 0.01 ppm = -1495. Without it every
  // tuned frequency is 14.95 ppm low (signals appear 150 Hz high at 10 MHz).
  si5351_Init(-1495);
  // Come back on the last frequency used (saved in flash); first boot keeps the default
  int32_t saved;
  if (Settings_LoadFreq(&saved) && saved >= FREQ_MIN && saved <= FREQ_MAX) freq = saved;
  tune(freq);       // LO, filter bank (GPIO init leaves both select pins low) and display
  si5351_EnableOutputs(1 << 0);   // CLK0 only -> CLK_LO -> flip-flops

  // Start I/Q sampling: calibrate both ADCs, start dual-mode DMA, then the 100 kHz trigger
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
  if (HAL_ADCEx_MultiModeStart_DMA(&hadc1, adcBuf, 2 * IQ_BLOCK) != HAL_OK) Error_Handler();
  Audio_Start();    // DAC on the same TIM6 trigger, so it starts in lockstep with the ADCs
  if (HAL_TIM_Base_Start(&htim6) != HAL_OK) Error_Handler();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  // Tuning request from the host (GNU Radio) over USB
	  int32_t req = hostFreqRequest;
	  if (req != 0) {
	    hostFreqRequest = 0;
	    if (req < FREQ_MIN) req = FREQ_MIN;
	    if (req > FREQ_MAX) req = FREQ_MAX;
	    if (req != freq) {
	      freq = req;
	      tune(freq);
	    }
	  }

	  // Save the frequency once it has stayed put for 2 s, so spinning the knob
	  // doesn't write flash on every click. Covers encoder and USB tuning alike.
	  static int32_t pendingFreq = 0;
	  static uint32_t changedAt = 0;
	  if (freq != pendingFreq) {
	    pendingFreq = freq;
	    changedAt = HAL_GetTick();
	  } else if (HAL_GetTick() - changedAt >= 2000) {
	    Settings_SaveFreq(freq);      // returns at once if already saved
	    changedAt = HAL_GetTick();    // next check in 2 s, not every pass
	  }

	  static uint16_t last = 0;
	  uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim3);
	  int16_t delta = (int16_t)(cnt - last);   // the cast makes counter wraparound work
	  // TIM3 is in TI12 encoder mode: 4 counts per EC11 detent. TI12 decodes the
	  // full quadrature sequence, so contact bounce only wiggles the count back and
	  // forth and always settles on the true position (TI1 mode could run away).
	  if (delta >= 4 || delta <= -4) {
		int16_t clicks = delta / 4;
		last += clicks * 4;                     // keeps any partial click for next time
		int32_t step = (HAL_GPIO_ReadPin(EC11_SW_GPIO_Port, EC11_SW_Pin) == GPIO_PIN_RESET)
		               ? 10000      			// pressed (low): fine, 10 kHz per click
		               : 100000;    			// released: coarse, 100 kHz per click
	    int32_t newFreq = freq + clicks * step;
	    if (newFreq < FREQ_MIN) newFreq = FREQ_MIN;
	    if (newFreq > FREQ_MAX) newFreq = FREQ_MAX;
	    if (newFreq != freq) {
	        freq = newFreq;
	        tune(freq);
	    }
	  }
	  // LEFT_BTN (button A): cycle AM -> USB -> LSB
	  static GPIO_PinState btnPrev = GPIO_PIN_SET;
	  static uint32_t btnTime = 0;
	  GPIO_PinState btn = HAL_GPIO_ReadPin(LEFT_BTN_GPIO_Port, LEFT_BTN_Pin);
	  if (btn != btnPrev && HAL_GetTick() - btnTime > 30) {   // 30 ms debounce
	    btnTime = HAL_GetTick();
	    btnPrev = btn;
	    if (btn == GPIO_PIN_RESET) {                          // pressed (active low)
	      Audio_SetMode((AudioMode)((Audio_GetMode() + 1) % MODE_COUNT));
	      displayMode();
	    }
	  }

	  // RIGHT_BTN (button B) held: 1 kHz test tone on AUDIO_SIG
	  Audio_SetTestTone(HAL_GPIO_ReadPin(RIGHT_BTN_GPIO_Port, RIGHT_BTN_Pin) == GPIO_PIN_RESET);

	  Audio_Check();

	  Waterfall_Task();   // FFT + redraw when a new row is due (~20 per second)

//	HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
//    HAL_Delay(500);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
