/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - DS18B20 + PCF8563T + Door + MPU6050 + SIM800L
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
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
#define MPU6050_WHO_AM_I_GENUINE 0x68U

#define DS18B20_PORT           GPIOA
#define DS18B20_PIN            GPIO_PIN_0
#define DS18B20_CONV_MS        750U
#define I2C_RETRY_INTERVAL_MS  1000U
#define DOOR_DEBOUNCE_MS       20U
#define SIM_CHECK_INTERVAL_MS  2000U
#define SIM_HTTP_INTERVAL_MS   10000U
#define JSON_INTERVAL_MS       1000U
#define LOOP_PERIOD_MS         1000U

#define SIM800L_APN            "internet.vodafone.net"
#define SIM800L_HTTP_URL       "http://qjawr-154-191-121-186.free.pinggy.net/"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile float current_temp_c = 0.0f;
volatile uint8_t temp_valid = 0;
volatile uint8_t sensor_detected = 0;
volatile uint32_t reading_interval_ms = 0;
volatile uint32_t conversion_elapsed_ms = 0;
static uint32_t last_reading_tick_ms = 0;
static uint8_t has_previous_reading = 0;
static uint8_t ds18b20_converting = 0;
static uint32_t ds18b20_conv_start_ms = 0;
static uint8_t ds18b20_pin_configured = 0;

volatile uint8_t pcf_detected = 0;
volatile uint8_t pcf_seconds_bcd = 0;
volatile uint8_t pcf_seconds_dec = 0;
volatile uint8_t pcf_vl_flag = 0;
volatile HAL_StatusTypeDef pcf_last_status = HAL_OK;
volatile PCF8563_Time_t pcf_now = {0};
static uint32_t last_pcf_probe_ms = 0;
volatile GPIO_PinState i2c_scl_pin = GPIO_PIN_SET; // PB8 physical level (GPIO_PIN_RESET = held low on breadboard)
volatile GPIO_PinState i2c_sda_pin = GPIO_PIN_SET; // PB9 physical level (GPIO_PIN_RESET = held low on breadboard)
volatile uint32_t i2c_recovery_count = 0;
static uint32_t last_i2c_recovery_ms = 0;

volatile GPIO_PinState door_pin_state = GPIO_PIN_SET;
volatile uint8_t door_open = 0; // 1 = open/unmagnetized (PA1 HIGH), 0 = closed/magnet near (PA1 LOW)
static uint8_t door_raw_prev = 0;
static uint32_t door_debounce_start_ms = 0;

volatile uint8_t mpu_addr_7bit = 0;      // Detected 7-bit address (0x68 or 0x69)
volatile uint8_t mpu_detected = 0;       // 1 if detected on I2C1, 0 otherwise
volatile uint8_t mpu_who_am_i = 0;       // Genuine MPU6050 = 0x68; clones/compatibles differ
volatile uint8_t mpu_id_ok = 0;          // 1 if WHO_AM_I == 0x68
volatile HAL_StatusTypeDef mpu_last_status = HAL_ERROR;
volatile MPU6050_Data_t mpu_data = {0};
static uint8_t mpu_initialized = 0;
static uint32_t last_mpu_probe_ms = 0;

volatile char sim_resp[64] = {0};
volatile uint16_t sim_resp_len = 0;
volatile uint8_t sim_detected = 0;
volatile HAL_StatusTypeDef sim_tx_status = HAL_ERROR;
volatile HAL_StatusTypeDef sim_rx_status = HAL_ERROR;
volatile uint32_t sim_baud = 38400;
volatile int sim_last_http_status = 0;
volatile uint8_t sim_http_step = 0;
volatile uint32_t sim_http_ok_count = 0;
volatile uint32_t sim_http_err_count = 0;
volatile char sim_csq_resp[48]   = {0};
volatile char sim_creg_resp[48]  = {0};
volatile char sim_cgatt_resp[48] = {0};
volatile char sim_sapbr_resp[64] = {0};
volatile char sim_http_resp[160] = {0};
static uint8_t sim_baud_idx = 0;
static uint8_t sim_fail_streak = 0;
static uint32_t last_sim_check_ms = 0;
static uint32_t last_http_send_ms = 0;

static uint32_t seq_counter = 0;
static char uart_json_buf[448];
static char http_json_buf[448];
static uint32_t last_json_send_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void delay_us(uint16_t us);
void DS18B20_InitPinOD(void);
uint8_t DS18B20_Start(void);
void DS18B20_Write(uint8_t data);
uint8_t DS18B20_Read(void);
uint8_t DS18B20_CRC8(const uint8_t *data, uint8_t len);
void DS18B20_Task(uint32_t now_ms);
static void I2C1_BusRecovery(void);
static void I2C1_RecoverIfStuck(uint32_t now_ms);
static HAL_StatusTypeDef SIM800L_SendAT(const char *cmd, const char *expect,
                                      char *out_buf, size_t out_sz, uint32_t timeout_ms);
static void SIM800L_RunDiagnostics(void);
static int SIM800L_HttpPostJSON(const char *apn, const char *url, const char *json_body);
static void SIM800L_HttpTask(uint32_t now_ms);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void delay_us(uint16_t us) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

static void I2C1_BusRecovery(void) {
    // Release any slave holding SDA low on I2C1 (PB8 = SCL, PB9 = SDA on Nucleo-F303RE)
    if (hi2c1.Instance == I2C1 && hi2c1.State != HAL_I2C_STATE_RESET) {
        (void)HAL_I2C_DeInit(&hi2c1);
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Pre-load ODR high before configuring open-drain outputs to avoid a low glitch
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    delay_us(15);

    for (uint8_t i = 0U; i < 9U; i++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        delay_us(15);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        delay_us(15);
    }

    // Generate STOP condition
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    delay_us(15);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    delay_us(15);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    delay_us(15);

    i2c_scl_pin = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    i2c_sda_pin = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);
}

static void I2C1_RecoverIfStuck(uint32_t now_ms) {
    i2c_scl_pin = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    i2c_sda_pin = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);

    if ((__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == SET) ||
        (hi2c1.State != HAL_I2C_STATE_READY)) {
        if ((now_ms - last_i2c_recovery_ms) < 500U) {
            return;
        }
        last_i2c_recovery_ms = now_ms;
        i2c_recovery_count++;

        (void)HAL_I2C_DeInit(&hi2c1);
        __HAL_RCC_I2C1_FORCE_RESET();
        delay_us(20);
        __HAL_RCC_I2C1_RELEASE_RESET();
        I2C1_BusRecovery();
        MX_I2C1_Init();
        mpu_initialized = 0U;
    }
}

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

static void PCF8563_Task(uint32_t now_ms) {
    if (!pcf_detected && (now_ms - last_pcf_probe_ms) < I2C_RETRY_INTERVAL_MS) {
        return;
    }
    last_pcf_probe_ms = now_ms;

    pcf_last_status = HAL_I2C_IsDeviceReady(&hi2c1, PCF8563_ADDR_8BIT, 1, 25);
    pcf_detected = (pcf_last_status == HAL_OK) ? 1U : 0U;

    if (pcf_detected) {
        pcf_last_status = PCF8563_GetTime(&pcf_now);
        if (pcf_last_status != HAL_OK) {
            pcf_detected = 0U;
        }
    }
}

static uint8_t MPU6050_FindAddress(HAL_StatusTypeDef *last_status_out) {
    uint8_t candidates[2] = {0x68U, 0x69U};
    HAL_StatusTypeDef first_status = HAL_ERROR;
    for (uint8_t i = 0U; i < 2U; i++) {
        uint16_t addr_8bit = (uint16_t)(candidates[i] << 1);
        HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c1, addr_8bit, 1, 25);
        if (i == 0U) {
            first_status = status;
        }
        if (status == HAL_OK) {
            if (last_status_out != NULL) {
                *last_status_out = HAL_OK;
            }
            return candidates[i];
        }
    }
    if (last_status_out != NULL) {
        *last_status_out = first_status;
    }
    return 0U;
}

static void MPU6050_Task(uint32_t now_ms) {
    if (!mpu_detected && (now_ms - last_mpu_probe_ms) < I2C_RETRY_INTERVAL_MS) {
        return;
    }
    last_mpu_probe_ms = now_ms;

    HAL_StatusTypeDef probe_status = HAL_ERROR;
    uint8_t found = MPU6050_FindAddress(&probe_status);
    if (found == 0U) {
        mpu_addr_7bit = 0U;
        mpu_detected = 0U;
        mpu_initialized = 0U;
        mpu_last_status = probe_status;
        return;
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
        mpu_detected = 0U;
        mpu_initialized = 0U;
        return;
    }
    mpu_who_am_i = who;
    // Clones/compatibles (e.g. 0x70-0x74) report other IDs but usually share the
    // same register map, so this is informational only and does not block operation.
    mpu_id_ok = (who == MPU6050_WHO_AM_I_GENUINE) ? 1U : 0U;

    if (!mpu_initialized) {
        uint8_t wake = 0x01U; // Clear sleep bit, clock source = PLL with X gyro reference
        status = HAL_I2C_Mem_Write(&hi2c1, addr_8bit, MPU6050_REG_PWR_MGMT_1,
                                   I2C_MEMADD_SIZE_8BIT, &wake, 1, 50);
        if (status != HAL_OK) {
            mpu_last_status = status;
            mpu_detected = 0U;
            return;
        }
        mpu_initialized = 1U;
    }

    uint8_t raw[14] = {0};
    status = HAL_I2C_Mem_Read(&hi2c1, addr_8bit, MPU6050_REG_ACCEL_XOUT,
                              I2C_MEMADD_SIZE_8BIT, raw, 14, 50);
    if (status == HAL_OK) {
        mpu_data.accel_x  = (int16_t)(((uint16_t)raw[0]  << 8) | raw[1]);
        mpu_data.accel_y  = (int16_t)(((uint16_t)raw[2]  << 8) | raw[3]);
        mpu_data.accel_z  = (int16_t)(((uint16_t)raw[4]  << 8) | raw[5]);
        mpu_data.temp_raw = (int16_t)(((uint16_t)raw[6]  << 8) | raw[7]);
        // Formula is for genuine MPU6050; may be off on clones (not sent in JSON)
        mpu_data.temp_c   = ((float)mpu_data.temp_raw / 340.0f) + 36.53f;
        mpu_data.gyro_x   = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
        mpu_data.gyro_y   = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
        mpu_data.gyro_z   = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);
    } else {
        mpu_detected = 0U;
        mpu_initialized = 0U;
    }

    mpu_last_status = status;
}

void DS18B20_InitPinOD(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = DS18B20_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL; // External 4.7k pull-up resistor used
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DS18B20_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
    ds18b20_pin_configured = 1U;
}

uint8_t DS18B20_Start(void) {
    if (!ds18b20_pin_configured) {
        DS18B20_InitPinOD();
    }

    uint8_t presence = 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
    delay_us(480);
    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET); // Release bus
    delay_us(80);
    presence = (HAL_GPIO_ReadPin(DS18B20_PORT, DS18B20_PIN) == GPIO_PIN_RESET) ? 1U : 0U;

    __set_PRIMASK(primask);
    delay_us(400);
    return presence;
}

void DS18B20_Write(uint8_t data) {
    if (!ds18b20_pin_configured) {
        DS18B20_InitPinOD();
    }

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t bit = (uint8_t)((data >> i) & 0x01U);
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        if (bit) {
            HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
            delay_us(2);
            HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
            delay_us(60);
        } else {
            HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
            delay_us(60);
            HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
            delay_us(4);
        }

        __set_PRIMASK(primask);
    }
}

uint8_t DS18B20_Read(void) {
    if (!ds18b20_pin_configured) {
        DS18B20_InitPinOD();
    }

    uint8_t value = 0U;
    for (uint8_t i = 0U; i < 8U; i++) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
        delay_us(2);
        HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET); // Release line for slave pull-down
        delay_us(10);
        if (HAL_GPIO_ReadPin(DS18B20_PORT, DS18B20_PIN) != GPIO_PIN_RESET) {
            value |= (uint8_t)(1U << i);
        }

        __set_PRIMASK(primask);
        delay_us(50);
    }
    return value;
}

uint8_t DS18B20_CRC8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < len; i++) {
        uint8_t inbyte = data[i];
        for (uint8_t j = 0U; j < 8U; j++) {
            uint8_t mix = (uint8_t)((crc ^ inbyte) & 0x01U);
            crc >>= 1U;
            if (mix) {
                crc ^= 0x8CU;
            }
            inbyte >>= 1U;
        }
    }
    return crc;
}

void DS18B20_Task(uint32_t now_ms) {
    if (!ds18b20_converting) {
        if (!DS18B20_Start()) {
            sensor_detected = 0U;
            temp_valid = 0U;
            return;
        }
        sensor_detected = 1U;
        DS18B20_Write(0xCCU); // Skip ROM
        DS18B20_Write(0x44U); // Convert T
        ds18b20_conv_start_ms = now_ms;
        ds18b20_converting = 1U;
        return;
    }

    if ((now_ms - ds18b20_conv_start_ms) < DS18B20_CONV_MS) {
        return; // Conversion still in progress; do not block main loop
    }

    ds18b20_converting = 0U;

    if (!DS18B20_Start()) {
        sensor_detected = 0U;
        temp_valid = 0U;
        return;
    }
    DS18B20_Write(0xCCU); // Skip ROM
    DS18B20_Write(0xBEU); // Read Scratchpad

    uint8_t scratch[9] = {0};
    uint8_t all_ff = 1U;
    for (uint8_t i = 0U; i < 9U; i++) {
        scratch[i] = DS18B20_Read();
        if (scratch[i] != 0xFFU) {
            all_ff = 0U;
        }
    }

    // Bus stuck high (no slave driving) reads as all 0xFF
    if (all_ff) {
        temp_valid = 0U;
        return;
    }

    if (DS18B20_CRC8(scratch, 8U) != scratch[8]) {
        temp_valid = 0U;
        return;
    }

    int16_t raw_temp = (int16_t)(((uint16_t)scratch[1] << 8) | (uint16_t)scratch[0]);

    // 85.0 C (0x0550) with COUNT_REMAIN = 0x0C is the power-on reset value,
    // meaning the conversion never actually completed
    if (raw_temp == 0x0550 && scratch[6] == 0x0CU) {
        temp_valid = 0U;
        return;
    }

    current_temp_c = (float)raw_temp / 16.0f;
    temp_valid = 1U;
    conversion_elapsed_ms = now_ms - ds18b20_conv_start_ms;
}

static void Door_Task(uint32_t now_ms) {
    door_pin_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    uint8_t raw_open = (door_pin_state == GPIO_PIN_SET) ? 1U : 0U;

    if (raw_open != door_raw_prev) {
        door_raw_prev = raw_open;
        door_debounce_start_ms = now_ms;
    } else if ((now_ms - door_debounce_start_ms) >= DOOR_DEBOUNCE_MS) {
        door_open = raw_open;
    }
}

static void SIM800L_TestAT(void) {
    static const uint32_t baud_table[3] = {38400U, 9600U, 115200U};
    const char cmd[] = "AT\r\n";
    uint8_t rx_buf[64] = {0};
    uint16_t total_len = 0U;

    if (!sim_detected && sim_fail_streak > 0U) {
        sim_baud_idx = (uint8_t)((sim_baud_idx + 1U) % 3U);
        sim_baud = baud_table[sim_baud_idx];
        huart1.Init.BaudRate = sim_baud;
        (void)HAL_UART_Init(&huart1);
    }

    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF | UART_CLEAR_IDLEF);
    __HAL_UART_FLUSH_DRREGISTER(&huart1);

    sim_tx_status = HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)(sizeof(cmd) - 1U), 50);

    uint32_t rx_start_ms = HAL_GetTick();
    while ((HAL_GetTick() - rx_start_ms) < 150U && total_len < (uint16_t)(sizeof(rx_buf) - 1U)) {
        uint8_t ch = 0U;
        HAL_StatusTypeDef rx_st = HAL_UART_Receive(&huart1, &ch, 1U, 20U);

        if (rx_st == HAL_OK) {
            rx_buf[total_len++] = ch;
            rx_buf[total_len] = '\0';

            if (strstr((const char *)rx_buf, "OK") != NULL ||
                strstr((const char *)rx_buf, "ERROR") != NULL) {
                break;
            }
        } else if (rx_st == HAL_ERROR) {
            __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
        }
    }

    sim_rx_status = (total_len > 0U) ? HAL_OK : HAL_TIMEOUT;
    rx_buf[total_len] = '\0';

    memcpy((void *)sim_resp, rx_buf, sizeof(rx_buf));
    sim_resp[63] = '\0';
    sim_resp_len = total_len;
    sim_detected = (strstr((const char *)sim_resp, "OK") != NULL) ? 1U : 0U;

    if (sim_detected) {
        sim_fail_streak = 0U;
    } else if (sim_fail_streak < 10U) {
        sim_fail_streak++;
    }
}

static HAL_StatusTypeDef SIM800L_SendAT(const char *cmd, const char *expect,
                                      char *out_buf, size_t out_sz, uint32_t timeout_ms) {
    uint16_t total = 0U;
    uint32_t start = HAL_GetTick();
    char local_buf[64] = {0};
    char *dst = (out_buf != NULL && out_sz > 1U) ? out_buf : local_buf;
    size_t cap = (out_buf != NULL && out_sz > 1U) ? (out_sz - 1U) : (sizeof(local_buf) - 1U);

    dst[0] = '\0';

    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                   UART_CLEAR_NEF | UART_CLEAR_OREF | UART_CLEAR_IDLEF);
    __HAL_UART_FLUSH_DRREGISTER(&huart1);

    if (HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)strlen(cmd), 200) != HAL_OK) {
        return HAL_ERROR;
    }

    while ((HAL_GetTick() - start) < timeout_ms && total < (uint16_t)cap) {
        uint8_t ch = 0U;
        HAL_StatusTypeDef rx_st = HAL_UART_Receive(&huart1, &ch, 1U, 20U);

        if (rx_st == HAL_OK) {
            dst[total++] = (char)ch;
            dst[total] = '\0';
            if (expect != NULL && strstr(dst, expect) != NULL) {
                return HAL_OK;
            }
            if (strstr(dst, "ERROR") != NULL) {
                return HAL_ERROR;
            }
        } else if (rx_st == HAL_ERROR) {
            __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                           UART_CLEAR_NEF | UART_CLEAR_OREF);
        }
    }

    return HAL_TIMEOUT;
}

static void SIM800L_RunDiagnostics(void) {
    char buf[64];

    (void)SIM800L_SendAT("AT+CMEE=2\r\n", "OK", buf, sizeof(buf), 1000);

    (void)SIM800L_SendAT("AT+CSQ\r\n", "OK", buf, sizeof(buf), 1000);
    memcpy((void *)sim_csq_resp, buf, sizeof(sim_csq_resp));
    sim_csq_resp[sizeof(sim_csq_resp) - 1U] = '\0';

    (void)SIM800L_SendAT("AT+CREG?\r\n", "OK", buf, sizeof(buf), 1000);
    memcpy((void *)sim_creg_resp, buf, sizeof(sim_creg_resp));
    sim_creg_resp[sizeof(sim_creg_resp) - 1U] = '\0';

    (void)SIM800L_SendAT("AT+CGATT?\r\n", "OK", buf, sizeof(buf), 1000);
    memcpy((void *)sim_cgatt_resp, buf, sizeof(sim_cgatt_resp));
    sim_cgatt_resp[sizeof(sim_cgatt_resp) - 1U] = '\0';

    (void)SIM800L_SendAT("AT+SAPBR=2,1\r\n", "OK", buf, sizeof(buf), 1000);
    memcpy((void *)sim_sapbr_resp, buf, sizeof(sim_sapbr_resp));
    sim_sapbr_resp[sizeof(sim_sapbr_resp) - 1U] = '\0';
}

#define SAVE_HTTP_RESP(step_num) do { \
    sim_http_step = (step_num); \
    memcpy((void *)sim_http_resp, resp, sizeof(sim_http_resp)); \
    sim_http_resp[sizeof(sim_http_resp) - 1U] = '\0'; \
} while (0)

static int SIM800L_HttpPostJSON(const char *apn, const char *url, const char *json_body) {
    char cmd[256];
    char resp[160];
    size_t body_len = strlen(json_body);
    int http_status = -1;

    memset(resp, 0, sizeof(resp));

    if (body_len == 0U) {
        SAVE_HTTP_RESP(0U);
        return -10;
    }

    (void)SIM800L_SendAT("AT+HTTPTERM\r\n", "OK", resp, sizeof(resp), 500);

    sim_http_step = 1U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+CGATT?\r\n", "+CGATT: 1", resp, sizeof(resp), 2000) != HAL_OK) {
        if (SIM800L_SendAT("AT+CGATT=1\r\n", "OK", resp, sizeof(resp), 5000) != HAL_OK) {
            SAVE_HTTP_RESP(1U);
            return -1;
        }
    }

    sim_http_step = 2U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"\r\n", "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(2U);
        return -2;
    }

    sim_http_step = 3U;
    memset(resp, 0, sizeof(resp));
    snprintf(cmd, sizeof(cmd), "AT+SAPBR=3,1,\"APN\",\"%s\"\r\n", apn);
    if (SIM800L_SendAT(cmd, "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(3U);
        return -3;
    }

    // Open GPRS bearer if not already open, then verify an IP address is assigned
    sim_http_step = 4U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+SAPBR=2,1\r\n", "+SAPBR: 1,1,", resp, sizeof(resp), 2000) != HAL_OK) {
        (void)SIM800L_SendAT("AT+SAPBR=1,1\r\n", "OK", resp, sizeof(resp), 10000);
        if (SIM800L_SendAT("AT+SAPBR=2,1\r\n", "+SAPBR: 1,1,", resp, sizeof(resp), 2000) != HAL_OK) {
            SAVE_HTTP_RESP(4U);
            return -4;
        }
    }

    sim_http_step = 5U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+HTTPINIT\r\n", "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(5U);
        return -5;
    }

    sim_http_step = 6U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+HTTPPARA=\"CID\",1\r\n", "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(6U);
        goto cleanup;
    }

    sim_http_step = 7U;
    memset(resp, 0, sizeof(resp));
    snprintf(cmd, sizeof(cmd), "AT+HTTPPARA=\"URL\",\"%s\"\r\n", url);
    if (SIM800L_SendAT(cmd, "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(7U);
        goto cleanup;
    }

    sim_http_step = 8U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+HTTPPARA=\"CONTENT\",\"application/json\"\r\n", "OK", resp, sizeof(resp), 1000) != HAL_OK) {
        SAVE_HTTP_RESP(8U);
        goto cleanup;
    }

    sim_http_step = 9U;
    memset(resp, 0, sizeof(resp));
    snprintf(cmd, sizeof(cmd), "AT+HTTPDATA=%u,5000\r\n", (unsigned int)body_len);
    if (SIM800L_SendAT(cmd, "DOWNLOAD", resp, sizeof(resp), 2000) != HAL_OK) {
        SAVE_HTTP_RESP(9U);
        goto cleanup;
    }

    sim_http_step = 10U;
    memset(resp, 0, sizeof(resp));
    if (HAL_UART_Transmit(&huart1, (uint8_t *)json_body, (uint16_t)body_len, 2000) != HAL_OK) {
        SAVE_HTTP_RESP(10U);
        goto cleanup;
    }
    if (SIM800L_SendAT("\r\n", "OK", resp, sizeof(resp), 5000) != HAL_OK) {
        SAVE_HTTP_RESP(10U);
        goto cleanup;
    }

    sim_http_step = 11U;
    memset(resp, 0, sizeof(resp));
    if (SIM800L_SendAT("AT+HTTPACTION=1\r\n", "+HTTPACTION:", resp, sizeof(resp), 15000) == HAL_OK) {
        size_t cur_len = strlen(resp);
        uint32_t extra_start = HAL_GetTick();
        while ((HAL_GetTick() - extra_start) < 500U && cur_len < (sizeof(resp) - 1U)) {
            uint8_t ch = 0U;
            if (HAL_UART_Receive(&huart1, &ch, 1U, 25U) == HAL_OK) {
                resp[cur_len++] = (char)ch;
                resp[cur_len] = '\0';
                if (ch == '\n') {
                    break;
                }
            }
        }

        SAVE_HTTP_RESP(12U);
        char *p = strstr(resp, "+HTTPACTION:");
        int method = 0;
        int datalen = 0;
        if (p != NULL && sscanf(p, "+HTTPACTION: %d,%d,%d", &method, &http_status, &datalen) == 3) {
            (void)method;
            (void)datalen;
        }
    } else {
        SAVE_HTTP_RESP(11U);
    }

cleanup:
    (void)SIM800L_SendAT("AT+HTTPTERM\r\n", "OK", resp, sizeof(resp), 1000);
    return http_status;
}

static void SIM800L_HttpTask(uint32_t now_ms) {
    if (!sim_detected) {
        return;
    }
    if ((now_ms - last_http_send_ms) < SIM_HTTP_INTERVAL_MS) {
        return;
    }
    if (http_json_buf[0] == '\0') {
        return;
    }

    last_http_send_ms = now_ms;
    SIM800L_RunDiagnostics();

    int status = SIM800L_HttpPostJSON(SIM800L_APN, SIM800L_HTTP_URL, http_json_buf);
    sim_last_http_status = status;

    if (status >= 200 && status < 300) {
        sim_http_ok_count++;
    } else {
        sim_http_err_count++;
    }
}

static void BioLock_SendLocalhostJSON(void) {
    seq_counter++;

    // G2 contract: -999.0 means sensor disconnected / no valid reading
    float temp_out = temp_valid ? current_temp_c : -999.0f;
    int32_t temp_centi = (int32_t)(temp_out * 100.0f + (temp_out >= 0.0f ? 0.5f : -0.5f));

    // IMU die temperature (G2 contract: raw / 340.0 + 36.53)
    float mpu_t = mpu_data.temp_c;
    int32_t mt_centi = (int32_t)(mpu_t * 100.0f + (mpu_t >= 0.0f ? 0.5f : -0.5f));
    const char *mt_sign = (mt_centi < 0) ? "-" : "";
    uint32_t mt_abs = (uint32_t)(mt_centi < 0 ? -mt_centi : mt_centi);
    const char *sign = (temp_centi < 0) ? "-" : "";
    uint32_t abs_centi = (uint32_t)(temp_centi < 0 ? -temp_centi : temp_centi);
    uint32_t temp_whole = abs_centi / 100U;
    uint32_t temp_frac  = abs_centi % 100U;

    int len = snprintf(
        uart_json_buf,
        sizeof(uart_json_buf),
        "{\"id\":\"nucleo-f303re-01\",\"seq\":%lu,\"temp_c\":%s%lu.%02lu,\"temp_valid\":%u,\"door_open\":%u,"
        "\"rtc\":\"20%02u-%02u-%02u %02u:%02u:%02u\",\"rtc_vl\":%u,"
        "\"ax\":%d,\"ay\":%d,\"az\":%d,\"gx\":%d,\"gy\":%d,\"gz\":%d,\"mpu_temp_c\":%s%lu.%02lu,"
        "\"pcf\":%u,\"mpu\":%u,\"sim\":%u}\n",
        (unsigned long)seq_counter,
        sign,
        (unsigned long)temp_whole,
        (unsigned long)temp_frac,
        (unsigned int)temp_valid,
        (unsigned int)door_open,
        (unsigned int)pcf_now.year,
        (unsigned int)pcf_now.month,
        (unsigned int)pcf_now.day,
        (unsigned int)pcf_now.hours,
        (unsigned int)pcf_now.minutes,
        (unsigned int)pcf_now.seconds,
        (unsigned int)pcf_vl_flag,
        (int)mpu_data.accel_x,
        (int)mpu_data.accel_y,
        (int)mpu_data.accel_z,
        (int)mpu_data.gyro_x,
        (int)mpu_data.gyro_y,
        (int)mpu_data.gyro_z,
        mt_sign,
        (unsigned long)(mt_abs / 100U),
        (unsigned long)(mt_abs % 100U),
        (unsigned int)pcf_detected,
        (unsigned int)mpu_detected,
        (unsigned int)sim_detected
    );

    if (len > 0 && len < (int)sizeof(uart_json_buf)) {
        memcpy(http_json_buf, uart_json_buf, (size_t)len + 1U);
        HAL_UART_Transmit(&huart2, (uint8_t *)uart_json_buf, (uint16_t)len, 100);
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);
  I2C1_BusRecovery();
  MX_I2C1_Init();
  DS18B20_InitPinOD();

  // Seed door state so a door that is already open at boot isn't reported closed
  door_pin_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
  door_raw_prev = (door_pin_state == GPIO_PIN_SET) ? 1U : 0U;
  door_open = door_raw_prev;
  door_debounce_start_ms = HAL_GetTick();

  // Only initialize RTC time if Voltage Low (VL) flag indicates lost backup power
  if (PCF8563_GetTime(&pcf_now) == HAL_OK && pcf_vl_flag) {
      PCF8563_Time_t init_time = {
          .seconds = 0,
          .minutes = 28,
          .hours   = 15,
          .day     = 30,
          .weekday = 1, // Monday
          .month   = 11,
          .year    = 26 // 2026
      };
      PCF8563_SetTime(&init_time);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now_ms = HAL_GetTick();
      if (has_previous_reading) {
          while ((HAL_GetTick() - last_reading_tick_ms) < LOOP_PERIOD_MS) {
              // Optional: service fast/non-blocking tasks here
          }
          now_ms = HAL_GetTick();
          reading_interval_ms = now_ms - last_reading_tick_ms;
      }
      last_reading_tick_ms = now_ms;
      has_previous_reading = 1U;

    Door_Task(now_ms);
    DS18B20_Task(now_ms);
    I2C1_RecoverIfStuck(now_ms);
    PCF8563_Task(now_ms);
    MPU6050_Task(now_ms);

    // Blink green LED (LD2) if sensor is detected; keep LED off if disconnected
    if (sensor_detected) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    } else {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }

    // Re-read the tick: the blocking calls above can take tens of ms
    uint32_t t_ms = HAL_GetTick();

    if ((t_ms - last_sim_check_ms) >= SIM_CHECK_INTERVAL_MS) {
        last_sim_check_ms = t_ms;
        SIM800L_TestAT();
    }

    t_ms = HAL_GetTick();
    if ((t_ms - last_json_send_ms) >= JSON_INTERVAL_MS) {
        last_json_send_ms = t_ms;
        BioLock_SendLocalhostJSON();
    }

    t_ms = HAL_GetTick();
    SIM800L_HttpTask(t_ms);

    HAL_Delay(50);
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_USART2
                              |RCC_PERIPHCLK_I2C1|RCC_PERIPHCLK_TIM2;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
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
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 38400;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
