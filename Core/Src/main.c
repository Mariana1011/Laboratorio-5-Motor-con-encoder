/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* --- Geometría y muestreo --- */
#define CPR_rueda         2772.0f
#define D_rueda_mm        33.4f
#define C_rueda_mm        (3.1415926f * D_rueda_mm)
#define TS_ms             100u
#define TS_s              (TS_ms / 1000.0f)

/* --- PWM / Puente H --- */
#define PWM_TIM_CH        TIM_CHANNEL_1

/* --- Límites y setup --- */
static float VMOT_SUPPLY_V    = 5.5f;   /* voltaje de la fuente en V */
static float DUTY_MIN_ACTIVO  = 0.08f;  /* <- si el motor no arranca, subirlo (ej. 0.08 → 0.12) */
static float DUTY_MAX         = 0.95f;  /* <- tope duty, bajarlo si el motor satura */

/* --- Modelo lineal (g) mm/s = ALFA*V + BETA --- */
#define ALFA_mmps_por_V   42.9f
#define BETA_mmps         (-15.7f)

/* --- Filtro FIR (d): promedio móvil configurable 2..32 --- */
#define FIR_MAX  32
static uint8_t FIR_N = 8;         /* <- ventana, más grande = más suave pero más retardo */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

/* Telemetría */
static volatile uint8_t bandera = 0;
static volatile uint8_t encabezado_pendiente = 0;
static uint32_t t0_ms = 0;
static uint32_t tiempo_prev_ms = 0;

/* Encoder */
static int16_t cuentas_previas = 0;

/* Filtro FIR buffers */
static float fifo_mm_s[FIR_MAX]  = {0};
static float fifo_rpm [FIR_MAX]  = {0};
static uint8_t fir_idx = 0;
static uint8_t fir_count = 0;
/* Paso de prueba (j) */
static uint8_t  step_running  = 0;
static float    step_target   = 0.0f;
static uint32_t step_tstart   = 0;
static uint32_t step_tsettle  = 0;
static uint8_t  step_reported = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

static inline void enviar_linea(const char *s);
static inline float FIR_push_avg(float *fifo, float x);
static inline int16_t VoltajeA_CCR(float V);
static inline float VoltajeDesdeVel_mmps(int32_t vel_mmps);
static void ArrancarConVelocidad_mmps(int32_t vel_mmps);
static inline void SetDirFWD(void);
static inline void SetDirREV(void);
static inline void SetDutyCCR(int16_t ccr);
static inline void MotorStop(void);
static void StepTest_Start(float v_mmps);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  /* Encoder */
  HAL_TIM_Base_Start(&htim4);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  __HAL_TIM_SET_COUNTER(&htim4, 0);
  cuentas_previas = 0;

  /* PWM + puente */
  HAL_TIM_PWM_Start(&htim3, PWM_TIM_CH);
  HAL_GPIO_WritePin(GPIOB, STBY_Pin, GPIO_PIN_RESET); /* inicialmente apagado */

  /* Tiempos */
  t0_ms          = HAL_GetTick();
  tiempo_prev_ms = t0_ms;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {


	  uint32_t ahora = HAL_GetTick();
	      if ((ahora - tiempo_prev_ms) >= TS_ms) {
	        tiempo_prev_ms = ahora;

	        /* Posición y variación */
	        int16_t cuentas_actuales  = (int16_t)TIM4->CNT;
	        int16_t variacion_cuentas = (int16_t)(cuentas_actuales - cuentas_previas);
	        cuentas_previas = cuentas_actuales;

	        /* Velocidades crudas */
	        float rps    = (float)variacion_cuentas / (CPR_rueda * TS_s);
	        float rpm_0  = rps * 60.0f;
	        float mm_s_0 = rps * C_rueda_mm;

	        /* Filtro FIR */
	        float mm_s = FIR_push_avg(fifo_mm_s, mm_s_0);
	        float rpm  = FIR_push_avg(fifo_rpm , rpm_0);

	        /* Tiempo de establecimiento (j) */
	        if (step_running) {
	          float tol = 0.05f * fabsf(step_target);
	          static uint8_t dentro = 0, cont = 0;
	          if (fabsf(mm_s - step_target) <= tol) {
	            if (!dentro) { dentro = 1; cont = 1; }
	            else { if (cont < 5) { cont++; } }
	            if (cont >= 5 && !step_reported) {
	              step_tsettle = ahora - step_tstart;
	              char m[64];
	              int n = snprintf(m, sizeof m, "### T_SETTLE=%lu ms\r\n", (unsigned long)step_tsettle);
	              if (n>0) { enviar_linea(m); }
	              step_reported = 1;
	              step_running  = 0;
	            }
	          } else {
	            dentro = 0; cont = 0;
	          }
	        }

	        /* Telemetría: t_ms,rpm,mm_s */
	        if (bandera) {
	          if (encabezado_pendiente) {
	            enviar_linea("t_ms,rpm,mm_s\r\n");
	            encabezado_pendiente = 0;
	          }
	          char buf[96];
	          int n = snprintf(buf, sizeof buf,
	                           "%lu,%.2f,%.2f\r\n",
	                           (unsigned long)(ahora - t0_ms),
	                           rpm, mm_s);
	          if (n>0) { enviar_linea(buf); }
	        }
	      }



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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 4799;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_FALLING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_FALLING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 5;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin|AIN2_Pin|STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : AIN1_Pin AIN2_Pin STBY_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin|AIN2_Pin|STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ====== USB ====== */
void USBRecibe(uint8_t* Buf, uint32_t *Len)
{
  char data[64] = {0};
  uint32_t n = (*Len < sizeof(data)-1) ? *Len : (sizeof(data)-1);
  memcpy(data, Buf, n);

  switch (data[0]) {
    case 'A': bandera = 1; encabezado_pendiente = 1; break;
    case 'B': bandera = 0; break;
    case 'Z':
      __HAL_TIM_SET_COUNTER(&htim4, 0);
      cuentas_previas = 0;
      t0_ms = HAL_GetTick();
      tiempo_prev_ms = t0_ms;
      memset(fifo_mm_s, 0, sizeof(fifo_mm_s));
      memset(fifo_rpm , 0, sizeof(fifo_rpm));
      fir_idx = 0; fir_count = 0;
      step_running = 0; step_reported = 0;
      break;
    case 'S': {
      int32_t vset = 0;
      sscanf(&data[1], "%ld", (long*)&vset);
      ArrancarConVelocidad_mmps(vset);
      break;
    }
    case 'T': {
      float v=0;
      sscanf(&data[1], "%f", &v);
      StepTest_Start(v);
      break;
    }
    case 'R': SetDirFWD(); break;
    case 'L': SetDirREV(); break;
    case 'D': {
      int duty_pct=0; sscanf(&data[1], "%d", &duty_pct);
      if (duty_pct<0) { duty_pct=0; }
      if (duty_pct>95){ duty_pct=95; }
      uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
      int16_t ccr  = (int16_t)lroundf((duty_pct/100.0f)*(float)arr);
      HAL_GPIO_WritePin(GPIOB, STBY_Pin, GPIO_PIN_SET);
      SetDutyCCR(ccr);
      break;
    }
    case 'X': MotorStop(); break;
    default: break;
  }
}

/* === Funciones === */
static inline void enviar_linea(const char *s){
  (void)CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s));
}
static inline void SetDirFWD(void){
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, AIN2_Pin, GPIO_PIN_RESET);
}
static inline void SetDirREV(void){
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, AIN2_Pin, GPIO_PIN_SET);
}
static inline void SetDutyCCR(int16_t ccr){
  if (ccr < 0) ccr = 0;
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
  if ((uint32_t)ccr > arr) ccr = (int16_t)arr;
  __HAL_TIM_SET_COMPARE(&htim3, PWM_TIM_CH, (uint32_t)ccr);
}
static inline void MotorStop(void){
  SetDutyCCR(0);
  HAL_GPIO_WritePin(GPIOB, STBY_Pin, GPIO_PIN_RESET);
}
static inline float FIR_push_avg(float *fifo, float x){
  fifo[fir_idx] = x;
  if (fir_count < FIR_N) { fir_count++; }
  fir_idx = (fir_idx + 1) % FIR_N;
  float acc = 0.0f;
  for (uint8_t i = 0; i < fir_count; i++) { acc += fifo[i]; }
  return acc / (float)fir_count;
}
static inline int16_t VoltajeA_CCR(float V){
  if (V < 0.0f) V = 0.0f;
  if (V > VMOT_SUPPLY_V) V = VMOT_SUPPLY_V;
  float duty = (VMOT_SUPPLY_V <= 1e-6f) ? 0.0f : (V / VMOT_SUPPLY_V);
  if (duty > 0.0f && duty < DUTY_MIN_ACTIVO) { duty = DUTY_MIN_ACTIVO; }
  if (duty > DUTY_MAX) { duty = DUTY_MAX; }
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
  int16_t ccr = (int16_t)lroundf(duty * (float)arr);
  return ccr;
}
static inline float VoltajeDesdeVel_mmps(int32_t vel_mmps){
  float v = (float)vel_mmps;
  if (fabsf(ALFA_mmps_por_V) < 1e-6f) { return 0.0f; }
  float V = (v - BETA_mmps) / ALFA_mmps_por_V;
  if (V < 0.0f) V = 0.0f;
  if (V > VMOT_SUPPLY_V) V = VMOT_SUPPLY_V;
  return V;
}
static void ArrancarConVelocidad_mmps(int32_t vel_mmps){
  HAL_GPIO_WritePin(GPIOB, STBY_Pin, GPIO_PIN_SET);
  if (vel_mmps == 0) { MotorStop(); return; }
  if (vel_mmps >= 0) { SetDirFWD(); } else { SetDirREV(); }
  float Vmag = VoltajeDesdeVel_mmps(abs(vel_mmps));
  int16_t ccr = VoltajeA_CCR(Vmag);
  SetDutyCCR(ccr);
}
static void StepTest_Start(float v_mmps){
  step_running  = 1;
  step_target   = v_mmps;
  step_tstart   = HAL_GetTick();
  step_tsettle  = 0;
  step_reported = 0;
  ArrancarConVelocidad_mmps((int32_t)roundf(v_mmps));
  char m[64];
  int n = snprintf(m, sizeof m, "### STEP target=%.1f mm_s\r\n", v_mmps);
  if (n>0) { enviar_linea(m); }
}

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

#ifdef  USE_FULL_ASSERT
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
