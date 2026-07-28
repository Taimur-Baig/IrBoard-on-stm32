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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Uart.h"
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N_ARRAY      5     /* 5 array receivers (proximity) */
#define ADC_AVG      16    /* ADC DMA scans averaged per reading (more = smoother) */
#define CAL_ROUNDS   64    /* baseline calibration averages at boot */
#define NOISE_GATE   15    /* delta below this is forced to 0 (post-baseline) */
#define BL_SHIFT     5     /* IIR baseline filter: new_bl = bl + (raw - bl) >> BL_SHIFT
                              shift=5 → α ≈ 1/32, very slow adaptation */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

volatile uint8_t adc_ready = 0;
uint16_t adc_buf[7];
uint16_t adc_snapshot[7];

/* ---- Hardware mapping ----
   ADC DMA buffer indices (scan direction forward by channel number):
     Index 0: PA0 / ADC_IN0  -> T_ADC  (temperature sensor)
     Index 1: PA1 / ADC_IN1  -> IR1    (barrier / ball trip-wire receiver)
     Index 2: PA3 / ADC_IN3  -> IR3    (array receiver 1)
     Index 3: PA5 / ADC_IN5  -> IR5    (array receiver 2)
     Index 4: PA6 / ADC_IN6  -> IR6    (array receiver 3)
     Index 5: PB0 / ADC_IN8  -> IR4    (array receiver 4)
     Index 6: PB1 / ADC_IN9  -> IR2    (array receiver 5)

   Emitters (active-low: GPIO_PIN_RESET = ON, GPIO_PIN_SET = OFF):
     Barrier:  IR_LED1 (PB7)  -> fires for ball trip-wire
     Array:    IR_LED2 (PB5), IR_LED3 (PB6), IR_LED4 (PB3), IR_LED5 (PB4)
               -> all 4 fire simultaneously for array measurement
*/

/* Barrier emitter */
#define BARRIER_EMIT_PORT  GPIOB
#define BARRIER_EMIT_PIN   IR_LED1_Pin
/* Barrier receiver ADC index */
#define BARRIER_RECV_IDX   1

/* Array receiver ADC indices (for the 5 receivers) */
static const uint8_t arr_recv_idx[N_ARRAY] = {3, 2, 4, 5, 6};
/* All 4 array emitter pins are on GPIOB */
#define ARRAY_EMIT_PORT    GPIOB
#define ARRAY_EMIT_PINS    (IR_LED2_Pin | IR_LED3_Pin | IR_LED4_Pin | IR_LED5_Pin)
/* All emitter pins mask (for turning everything off) */
#define ALL_EMIT_GPIOB     (IR_LED1_Pin | IR_LED2_Pin | IR_LED3_Pin | IR_LED4_Pin | IR_LED5_Pin)

/* Adaptive baseline: starts from boot calibration, then slowly tracks ambient
   drift via IIR filter when readings are below the noise gate (i.e. "nothing
   present").  This prevents stale calibration from causing phantom readings. */
static int32_t baseline_arr[N_ARRAY] = {0};  /* stored << BL_SHIFT for precision */
static int32_t baseline_barrier = 0;

void HALUartTransmitFunction(const uint8_t* data, uint16_t len) {
    HAL_UART_Transmit(&huart1, (uint8_t*)data, len, 1000);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    memcpy(adc_snapshot, adc_buf, sizeof(adc_snapshot));
    adc_ready = 1;
}

/* Microsecond-level delay function */
static void delay_us(uint32_t us) {
    __IO uint32_t count = us * 6; // roughly 48 cycles per us at 48MHz
    while (count--) {
        __NOP();
    }
}

/* Reads a snapshot of all 5 channels simultaneously from the DMA buffer with customizable average count */
static void readAllChannelsCount(int results[N_ARRAY], int count) {
    uint32_t sums[N_ARRAY] = {0};
    for (int avg = 0; avg < count; avg++) {
        adc_ready = 0;
        while (!adc_ready);
        for (int i = 0; i < N_ARRAY; i++) {
            sums[i] += adc_snapshot[arr_recv_idx[i]];
        }
    }
    for (int i = 0; i < N_ARRAY; i++) {
        results[i] = (int)(sums[i] / count);
    }
}

/* Turn ALL emitters off (active-low: SET = off) */
static void allEmittersOff(void) {
    HAL_GPIO_WritePin(GPIOB, ALL_EMIT_GPIOB, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, IR_LED_Pin, GPIO_PIN_SET);
}

/* Diagnostic Scan: Fire each of the 6 emitters, measure all 6 receivers */
static void hardwareScan(void) {
    GPIO_TypeDef* ports[6] = {GPIOA, GPIOB, GPIOB, GPIOB, GPIOB, GPIOB};
    uint16_t pins[6] = {IR_LED_Pin, IR_LED1_Pin, IR_LED2_Pin, IR_LED3_Pin, IR_LED4_Pin, IR_LED5_Pin};
    const char* led_names[6] = {"LED_PA12", "LED1", "LED2", "LED3", "LED4", "LED5"};
    
    // Receivers: 1=IR1, 2=IR3, 3=IR5, 4=IR6, 5=IR4, 6=IR2
    
    for (int e = 0; e < 6; e++) {
        int amb1[7] = {0}, act[7] = {0}, amb2[7] = {0};
        
        allEmittersOff();
        delay_us(500);
        for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while(!adc_ready); for(int i=1; i<=6; i++) amb1[i] += adc_snapshot[i]; }
        
        HAL_GPIO_WritePin(ports[e], pins[e], GPIO_PIN_RESET);
        delay_us(500);
        for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while(!adc_ready); for(int i=1; i<=6; i++) act[i] += adc_snapshot[i]; }
        
        HAL_GPIO_WritePin(ports[e], pins[e], GPIO_PIN_SET);
        delay_us(500);
        for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while(!adc_ready); for(int i=1; i<=6; i++) amb2[i] += adc_snapshot[i]; }
        
        char buf[120];
        int n = snprintf(buf, sizeof(buf), "SCAN %s: ", led_names[e]);
        for(int i=1; i<=6; i++) {
            int a1 = amb1[i]/8; int a2 = amb2[i]/8; int ac = act[i]/8;
            int diff = ac - ((a1+a2)/2);
            if (diff < 0) diff = -diff;
            n += snprintf(buf+n, sizeof(buf)-n, "%d ", diff);
        }
        snprintf(buf+n, sizeof(buf)-n, "\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
    }
}

/* Measure barrier receiver with a 3-point differential chop */
static void measureBarrier(int *result) {
    int amb1, act, amb2;
    uint32_t sum;

    /* 1. Ambient 1 (OFF) */
    allEmittersOff();
    delay_us(500);
    sum = 0;
    for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while (!adc_ready); sum += adc_snapshot[BARRIER_RECV_IDX]; }
    amb1 = sum / 8;

    /* 2. Active (ON) */
    HAL_GPIO_WritePin(BARRIER_EMIT_PORT, BARRIER_EMIT_PIN, GPIO_PIN_RESET); /* ON */
    delay_us(500);
    sum = 0;
    for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while (!adc_ready); sum += adc_snapshot[BARRIER_RECV_IDX]; }
    act = sum / 8;

    /* 3. Ambient 2 (OFF) */
    HAL_GPIO_WritePin(BARRIER_EMIT_PORT, BARRIER_EMIT_PIN, GPIO_PIN_SET);   /* OFF */
    delay_us(500);
    sum = 0;
    for (int avg = 0; avg < 8; avg++) { adc_ready = 0; while (!adc_ready); sum += adc_snapshot[BARRIER_RECV_IDX]; }
    amb2 = sum / 8;

    /* Compute 3-point delta: absolute difference */
    int amb_avg = (amb1 + amb2) / 2;
    int diff = act - amb_avg;
    *result = (diff < 0) ? -diff : diff;
}

/* Measure all 5 array receivers in one shot using a 3-point differential chop (Ambient1 -> Active -> Ambient2)
   to cancel linear 100Hz/120Hz ambient light hum. */
static void measureArray(int results[N_ARRAY]) {
    int amb1[N_ARRAY], act[N_ARRAY], amb2[N_ARRAY];

    /* 1. Ambient 1 (OFF) */
    allEmittersOff();
    delay_us(300);
    readAllChannelsCount(amb1, 16);

    /* 2. Active (ON) */
    HAL_GPIO_WritePin(ARRAY_EMIT_PORT, ARRAY_EMIT_PINS, GPIO_PIN_RESET); /* ON */
    HAL_GPIO_WritePin(GPIOA, IR_LED_Pin, GPIO_PIN_RESET); /* ON */
    delay_us(300);
    readAllChannelsCount(act, 16);

    /* 3. Ambient 2 (OFF) */
    HAL_GPIO_WritePin(ARRAY_EMIT_PORT, ARRAY_EMIT_PINS, GPIO_PIN_SET);   /* OFF */
    HAL_GPIO_WritePin(GPIOA, IR_LED_Pin, GPIO_PIN_SET);   /* OFF */
    delay_us(300);
    readAllChannelsCount(amb2, 16);

    /* Compute 3-point delta: absolute difference */
    for (int i = 0; i < N_ARRAY; i++) {
        int amb_avg = (amb1[i] + amb2[i]) / 2;
        int diff = act[i] - amb_avg;
        results[i] = (diff < 0) ? -diff : diff;
    }
}

/* Boot-time baseline calibration: take CAL_ROUNDS measurements with nothing in
   front of the sensors and average to establish the "zero" noise floor.
   Result is stored left-shifted by BL_SHIFT for IIR filter precision. */
static void calibrateBaseline(void) {
    int32_t sum_arr[N_ARRAY] = {0};
    int32_t sum_barrier = 0;
    int arr_raw[N_ARRAY];
    int barrier_raw;

    for (int r = 0; r < CAL_ROUNDS; r++) {
        measureArray(arr_raw);
        measureBarrier(&barrier_raw);
        for (int i = 0; i < N_ARRAY; i++) {
            sum_arr[i] += arr_raw[i];
        }
        sum_barrier += barrier_raw;
    }

    for (int i = 0; i < N_ARRAY; i++) {
        /* Store baseline left-shifted for IIR precision */
        baseline_arr[i] = (int32_t)(sum_arr[i] / CAL_ROUNDS) << BL_SHIFT;
    }
    baseline_barrier = (int32_t)(sum_barrier / CAL_ROUNDS) << BL_SHIFT;
}

/* Adaptive baseline update: if the current reading is low (nothing present),
   slowly nudge the baseline towards the current raw measurement.
   bl_shifted = bl_shifted + (raw_shifted - bl_shifted) >> BL_SHIFT
   This is an IIR / exponential moving average with α ≈ 1/32. */
static void updateBaseline(const int raw[N_ARRAY], const int filtered[N_ARRAY], int barrier_raw, int barrier_filtered) {
    for (int i = 0; i < N_ARRAY; i++) {
        if (filtered[i] == 0) {  /* nothing detected → safe to adapt */
            int32_t raw_shifted = (int32_t)raw[i] << BL_SHIFT;
            baseline_arr[i] += (raw_shifted - baseline_arr[i]) >> BL_SHIFT;
        }
    }
    if (barrier_filtered == 0) {
        int32_t b_raw_shifted = (int32_t)barrier_raw << BL_SHIFT;
        baseline_barrier += (b_raw_shifted - baseline_barrier) >> BL_SHIFT;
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
  MX_ADC_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  RegisterUartTransmitFunction(HALUartTransmitFunction);

  // TURN BARRIER LEDS ON PERMANENTLY FOR CAMERA TEST
  HAL_GPIO_WritePin(GPIOB, IR_LED1_Pin, GPIO_PIN_RESET); 
  HAL_GPIO_WritePin(GPIOA, IR_LED_Pin, GPIO_PIN_RESET);

  /* Run ADC self-calibration */
  if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
  {
    /* Calibration Error */
    Error_Handler();
  }

  /* Start ADC and DMA */
  HAL_ADC_Start_DMA(&hadc, (uint32_t*)adc_buf, 7);
  HAL_Delay(2000); /* let DMA fill + stabilise */

  /* All emitters off before calibration */
  allEmittersOff();
  HAL_Delay(100);

  /* Baseline calibration: establish noise floor with nothing present */
  calibrateBaseline();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ---- 5 array receivers ---- */
    int arr_raw[N_ARRAY];
    measureArray(arr_raw);
    int arr[N_ARRAY];
    static int arr_smooth[N_ARRAY] = {0};
    for (int i = 0; i < N_ARRAY; i++) {
        /* Baseline is stored left-shifted; get integer part */
        int bl = (int)(baseline_arr[i] >> BL_SHIFT);
        int val = arr_raw[i] - bl;
        if (val < NOISE_GATE) val = 0;

        /* IIR filter: smooths out the 10Hz beating hum */
        arr_smooth[i] = arr_smooth[i] + ((val - arr_smooth[i]) >> 2);
        arr[i] = arr_smooth[i];
    }

    /* ---- Barrier receiver ---- */
    int barrier_raw;
    measureBarrier(&barrier_raw);
    int barrier;
    int b_bl = (int)(baseline_barrier >> BL_SHIFT);
    
    /* For a break-beam, barrier_raw drops when blocked. 
       So signal = baseline (unbroken) - current (broken/unbroken) */
    barrier = b_bl - barrier_raw;
    if (barrier < NOISE_GATE) barrier = 0;

    /* Adapt baseline slowly when nothing is detected */
    updateBaseline(arr_raw, arr, barrier_raw, barrier);

    // Temperature calculation from adc_buf[0] (MCP9701A on PA0)
    uint32_t adc_val = adc_buf[0];
    uint32_t mv = (adc_val * 3300) / 4095; // F0 ADC is 12-bit
    // Subtract 58 (5.8C) offset to compensate for PCB self-heating/voltage tolerances
    int32_t temp_c_x10 = (((int32_t)mv - 400) * 20 / 39) - 58;
    int32_t temp_int = temp_c_x10 / 10;
    int32_t temp_frac = temp_c_x10 % 10;
    if (temp_frac < 0) temp_frac = -temp_frac;

    char line[150];
    int n = snprintf(line, sizeof(line),
        "IB,%d,RawB,%d,A,%d,%d,%d,%d,%d,Temp:%ld.%ldC\r\n", 
        barrier, barrier_raw, arr[0], arr[1], arr[2], arr[3], arr[4], temp_int, temp_frac);
    HAL_UART_Transmit(&huart1, (uint8_t*)line, n, HAL_MAX_DELAY);
    
    // Keep them on at the end of the loop too, overriding any allEmittersOff()
    HAL_GPIO_WritePin(GPIOB, IR_LED1_Pin, GPIO_PIN_RESET); 
    HAL_GPIO_WritePin(GPIOA, IR_LED_Pin, GPIO_PIN_RESET);
    
    HAL_Delay(10);
  /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI14|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
