/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - DS18B20 + PCF8563T + Door + MPU6050
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t seconds;
    uint8_t minutes;
    uint8_t hours;
    uint8_t day;
    uint8_t weekday;
    uint8_t month;
    uint8_t year; // Two-digit year (e.g., 26 for 2026)
} PCF8563_Time_t;

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp_raw;
    float   temp_c;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} MPU6050_Data_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PCF8563_ADDR_7BIT      0x51U
#define PCF8563_ADDR_8BIT      ((uint16_t)(PCF8563_ADDR_7BIT << 1))
#define PCF8563_REG_VL_SECONDS 0x02U

#define MPU6050_REG_PWR_MGMT_1 0x6BU
#define MPU6050_REG_ACCEL_XOUT 0x3BU
#define MPU6050_REG_WHO_AM_I   0x75U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile float current_temp_c = 0.0f;
volatile uint8_t sensor_detected = 0;
volatile uint32_t reading_interval_ms = 0;
volatile uint32_t conversion_elapsed_us = 0;
static uint32_t last_reading_tick_ms = 0;
static uint8_t has_previous_reading = 0;

volatile uint8_t pcf_detected = 0;
volatile uint8_t pcf_seconds_bcd = 0;
volatile uint8_t pcf_seconds_dec = 0;
volatile uint8_t pcf_vl_flag = 0;
volatile HAL_StatusTypeDef pcf_last_status = HAL_OK;
volatile PCF8563_Time_t pcf_now = {0};

volatile GPIO_PinState door_pin_state = GPIO_PIN_SET;
volatile uint8_t door_open = 0; // 1 = open/unmagnetized (PA1 HIGH), 0 = closed/magnet near (PA1 LOW)

volatile uint8_t mpu_addr_7bit = 0;      // Detected 7-bit address (0x68 or 0x69)
volatile uint8_t mpu_detected = 0;       // 1 if detected on I2C1, 0 otherwise
volatile uint8_t mpu_who_am_i = 0;       // Expected 0x68 (104)
volatile HAL_StatusTypeDef mpu_last_status = HAL_ERROR;
volatile MPU6050_Data_t mpu_data = {0};
static uint8_t mpu_initialized = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
void delay_us(uint16_t us);
void DS18B20_SetPinOutput(void);
void DS18B20_SetPinInput(void);
uint8_t DS18B20_Start(void);
void DS18B20_Write(uint8_t data);
uint8_t DS18B20_Read(void);
float DS18B20_GetTemp(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t bcd_to_dec(uint8_t val) {
    return (uint8_t)(((val >> 4) * 10U) + (val & 0x0FU));
}

static uint8_t dec_to_bcd(uint8_t val) {
    return (uint8_t)(((val / 10U) << 4) | (val % 10U));
}

static HAL_StatusTypeDef PCF8563_SetTime(const PCF8563_Time_t *t) {
    uint8_t buf[7];
    buf[0] = dec_to_bcd(t->seconds) & 0x7FU; // Bit 7 = 0 clears VL flag
    buf[1] = dec_to_bcd(t->minutes) & 0x7FU;
    buf[2] = dec_to_bcd(t->hours)   & 0x3FU;
    buf[3] = dec_to_bcd(t->day)     & 0x3FU;
    buf[4] = t->weekday             & 0x07U;
    buf[5] = dec_to_bcd(t->month)   & 0x1FU;
    buf[6] = dec_to_bcd(t->year);

    return HAL_I2C_Mem_Write(&hi2c1, PCF8563_ADDR_8BIT, PCF8563_REG_VL_SECONDS,
                             I2C_MEMADD_SIZE_8BIT, buf, 7, 50);
}

static HAL_StatusTypeDef PCF8563_GetTime(volatile PCF8563_Time_t *t) {
    uint8_t buf[7] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, PCF8563_ADDR_8BIT,
                                                PCF8563_REG_VL_SECONDS,
                                                I2C_MEMADD_SIZE_8BIT, buf, 7, 50);
    if (status == HAL_OK) {
        pcf_vl_flag     = (buf[0] & 0x80U) ? 1U : 0U;
        pcf_seconds_bcd = (uint8_t)(buf[0] & 0x7FU);
        pcf_seconds_dec = bcd_to_dec(pcf_seconds_bcd);

        t->seconds = pcf_seconds_dec;
        t->minutes = bcd_to_dec((uint8_t)(buf[1] & 0x7FU));
        t->hours   = bcd_to_dec((uint8_t)(buf[2] & 0x3FU));
        t->day     = bcd_to_dec((uint8_t)(buf[3] & 0x3FU));
        t->weekday = (uint8_t)(buf[4] & 0x07U);
        t->month   = bcd_to_dec((uint8_t)(buf[5] & 0x1FU));
        t->year    = bcd_to_dec(buf[6]);
    }
    return status;
}

static uint8_t MPU6050_FindAddress(void) {
    uint8_t candidates[2] = {0x68U, 0x69U};
    for (uint8_t i = 0U; i < 2U; i++) {
        uint16_t addr_8bit = (uint16_t)(candidates[i] << 1);
        if (HAL_I2C_IsDeviceReady(&hi2c1, addr_8bit, 3, 50) == HAL_OK) {
            return candidates[i];
        }
    }
    return 0U;
}

static HAL_StatusTypeDef MPU6050_InitAndRead(volatile MPU6050_Data_t *out) {
    uint8_t found = MPU6050_FindAddress();
    if (found == 0U) {
        mpu_addr_7bit = 0U;
        mpu_detected = 0U;
        mpu_initialized = 0U;
        mpu_last_status = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x68U << 1), 2, 50);
        return mpu_last_status;
    }

    mpu_addr_7bit = found;
    mpu_detected = 1U;
    uint16_t addr_8bit = (uint16_t)(mpu_addr_7bit << 1);

    uint8_t who = 0U;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, addr_8bit,
                                                MPU6050_REG_WHO_AM_I,
                                                I2C_MEMADD_SIZE_8BIT, &who, 1, 50);
    if (status != HAL_OK) {
        mpu_last_status = status;
        return status;
    }
    mpu_who_am_i = who;

    if (!mpu_initialized) {
        uint8_t wake = 0x00U; // Clear sleep bit in PWR_MGMT_1
        status = HAL_I2C_Mem_Write(&hi2c1, addr_8bit, MPU6050_REG_PWR_MGMT_1,
                                   I2C_MEMADD_SIZE_8BIT, &wake, 1, 50);
        if (status != HAL_OK) {
            mpu_last_status = status;
            return status;
        }
        mpu_initialized = 1U;
    }

    uint8_t raw[14] = {0};
    status = HAL_I2C_Mem_Read(&hi2c1, addr_8bit, MPU6050_REG_ACCEL_XOUT,
                              I2C_MEMADD_SIZE_8BIT, raw, 14, 50);
    if (status == HAL_OK) {
        out->accel_x  = (int16_t)((raw[0]  << 8) | raw[1]);
        out->accel_y  = (int16_t)((raw[2]  << 8) | raw[3]);
        out->accel_z  = (int16_t)((raw[4]  << 8) | raw[5]);
        out->temp_raw = (int16_t)((raw[6]  << 8) | raw[7]);
        out->temp_c   = ((float)out->temp_raw / 340.0f) + 36.53f;
        out->gyro_x   = (int16_t)((raw[8]  << 8) | raw[9]);
        out->gyro_y   = (int16_t)((raw[10] << 8) | raw[11]);
        out->gyro_z   = (int16_t)((raw[12] << 8) | raw[13]);
    }

    mpu_last_status = status;
    return status;
}

void delay_us(uint16_t us) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

void DS18B20_SetPinOutput(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void DS18B20_SetPinInput(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL; // External 4.7k pull-up resistor used
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

uint8_t DS18B20_Start(void) {
    uint8_t response = 0;
    DS18B20_SetPinOutput();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
    delay_us(480);

    DS18B20_SetPinInput();
    delay_us(80);

    if (!(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0))) {
        response = 1; // Sensor pulled line low (detected)
    }
    delay_us(400);
    return response;
}

void DS18B20_Write(uint8_t data) {
    DS18B20_SetPinOutput();
    for (int i = 0; i < 8; i++) {
        if ((data & (1 << i)) != 0) {
            DS18B20_SetPinOutput();
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
            delay_us(2);
            DS18B20_SetPinInput();
            delay_us(60);
        } else {
            DS18B20_SetPinOutput();
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
            delay_us(60);
            DS18B20_SetPinInput();
        }
    }
}

uint8_t DS18B20_Read(void) {
    uint8_t value = 0;
    DS18B20_SetPinInput();
    for (int i = 0; i < 8; i++) {
        DS18B20_SetPinOutput();
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        delay_us(2);

        DS18B20_SetPinInput();
        delay_us(10);
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0)) {
            value |= (1 << i);
        }
        delay_us(50);
    }
    return value;
}

float DS18B20_GetTemp(void) {
    if (!DS18B20_Start()) {
        sensor_detected = 0;
        return -999.0f;
    }
    sensor_detected = 1;
    DS18B20_Write(0xCC); // Skip ROM
    DS18B20_Write(0x44); // Convert T
    HAL_Delay(750);      // Wait 750 ms for conversion

    if (!DS18B20_Start()) return -999.0f;
    DS18B20_Write(0xCC); // Skip ROM
    DS18B20_Write(0xBE); // Read Scratchpad

    uint8_t temp_l = DS18B20_Read();
    uint8_t temp_h = DS18B20_Read();
    int16_t raw_temp = (temp_h << 8) | temp_l;
    return (float)raw_temp / 16.0f;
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);

  // Set once on initial run, then comment out so resets keep live time
  PCF8563_Time_t init_time = {
      .seconds = 0,
      .minutes = 28,
      .hours   = 15,
      .day     = 22,
      .weekday = 0, // Sunday
      .month   = 11,
      .year    = 26 // 2026
  };
  PCF8563_SetTime(&init_time);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now_ms = HAL_GetTick();
    if (has_previous_reading) {
        reading_interval_ms = now_ms - last_reading_tick_ms;
    }
    last_reading_tick_ms = now_ms;
    has_previous_reading = 1;

    door_pin_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    door_open = (door_pin_state == GPIO_PIN_SET) ? 1U : 0U;

    uint32_t t_start_us = __HAL_TIM_GET_COUNTER(&htim2);
    current_temp_c = DS18B20_GetTemp();
    conversion_elapsed_us = __HAL_TIM_GET_COUNTER(&htim2) - t_start_us;

    door_pin_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    door_open = (door_pin_state == GPIO_PIN_SET) ? 1U : 0U;

    pcf_last_status = HAL_I2C_IsDeviceReady(&hi2c1, PCF8563_ADDR_8BIT, 3, 50);
    pcf_detected = (pcf_last_status == HAL_OK) ? 1U : 0U;

    if (pcf_detected) {
        pcf_last_status = PCF8563_GetTime(&pcf_now);
    }

    (void)MPU6050_InitAndRead(&mpu_data);

    door_pin_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    door_open = (door_pin_state == GPIO_PIN_SET) ? 1U : 0U;

    // Blink green LED (LD2) if sensor is detected; keep LED off if disconnected
    if (sensor_detected) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    } else {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }

    HAL_Delay(250);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_TIM2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 38400;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 LD2_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_0|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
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
