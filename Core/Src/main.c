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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct { float ax, ay, az, gx, gy, gz; } imu_t;   // accel in g, gyro in deg/s
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LSM_ADDR     (0x6A << 1)      // LSM6DSOX I2C address (8-bit form)
#define LOOP_HZ      200              // control loop rate, set by TIM6
#define DT           (1.0f / LOOP_HZ) // seconds per loop
#define ALPHA        0.98f            // complementary filter: trust in the gyro
#define RAD2DEG      57.29578f
#define PWM_ARR      4199U            // TIM1 auto-reload (20 kHz)
#define TEST_DUTY    300              // bring-up test duty, per mille
#define BTN_LOCKOUT  50               // 250 ms of 200 Hz ticks
#define BTN_PORT     GPIOC            // Nucleo B1, active low
#define BTN_PIN      GPIO_PIN_13
#define I2C_TIMEOUT  8000U           // ~1 ms: each poll is ~10 cycles at 84 MHz; a byte takes ~22 us, so this is ample
                                      // yet a dead bus still fails well inside the 5 ms loop period
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t  loop_tick = 0;   // set by the TIM6 interrupt every 5 ms
volatile uint32_t overruns  = 0;   // ticks that arrived before the last one was handled
volatile uint32_t read_fails = 0;  // main-loop IMU reads that failed
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---------- TB6612FNG motor driver ---------- */
// motor: 'A' or 'B'; duty: -1000..1000 per mille (clamped). 0 = both inputs low (stop).
static void motor_set(char motor, int duty)
{
  if (duty > 1000) duty = 1000;
  if (duty < -1000) duty = -1000;
  uint32_t ccr = (uint32_t)(duty < 0 ? -duty : duty) * (PWM_ARR + 1U) / 1000U;
  GPIO_PinState in1 = (duty > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET;
  GPIO_PinState in2 = (duty < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  if (motor == 'A') {
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, in1);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, in2);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
  } else if (motor == 'B') {
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, in1);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, in2);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr);
  }
}

// Test modes, cycled by B1
static const char *const mode_name[] = {
  "STOP", "A FWD 30%", "A REV 30%", "B FWD 30%", "B REV 30%"
};
#define NUM_MODES (sizeof mode_name / sizeof mode_name[0])

static void apply_mode(uint8_t mode)
{
  motor_set('A', mode == 1 ? TEST_DUTY : mode == 2 ? -TEST_DUTY : 0);
  motor_set('B', mode == 3 ? TEST_DUTY : mode == 4 ? -TEST_DUTY : 0);
}

/* ---------- printf over USART2 (ST-LINK virtual COM port) ---------- */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

/* ---------- Register-level I2C1 driver (STM32F4) ---------- */

// 5 us busy-wait using the DWT cycle counter (enabled in main); wrap-safe unsigned subtraction
static void delay_5us(void)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = 5U * (SystemCoreClock / 1000000U);
  // iteration cap: if the counter is not running this still exits (each pass takes >= 1 cycle)
  for (uint32_t n = 0; n < ticks && (DWT->CYCCNT - start) < ticks; n++) { }
}

// Free a stuck I2C bus (e.g. IMU left holding SDA low after a reset mid-transfer)
// and restore the peripheral.
static void i2c_recover(void)
{
  GPIO_InitTypeDef g = {0};

  HAL_I2C_DeInit(&hi2c1);                         // also releases PB8/PB9

  g.Pin   = GPIO_PIN_8 | GPIO_PIN_9;              // SCL, SDA as open-drain GPIO (idle high)
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &g);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  delay_5us();

  // A slave stuck mid-byte lets go of SDA after at most 9 clocks
  for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET; i++) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);  delay_5us();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);    delay_5us();
  }

  // Manual STOP: SDA low -> high while SCL is high
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);    delay_5us();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);      delay_5us();

  HAL_I2C_Init(&hi2c1);                           // restore peripheral and AF4 pins

  if (I2C1->SR2 & I2C_SR2_BUSY) {                 // peripheral still thinks the bus is busy
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;
    HAL_I2C_Init(&hi2c1);
  }
}

// Print an error once per second, forever. TIM6 is not running yet.
static void halt_with_error(const char *msg, int code)
{
  while (1) {
    printf("ERROR: %s (code %d)\r\n", msg, code);
    HAL_Delay(1000);
  }
}

// Wait for a flag in SR1. Returns -1 on NACK, -2 on timeout.
static int i2c_wait_sr1(uint32_t flag)
{
  uint32_t t = I2C_TIMEOUT;
  while (!(I2C1->SR1 & flag)) {
    if (I2C1->SR1 & I2C_SR1_AF) {          // device did not acknowledge
      I2C1->SR1 &= ~I2C_SR1_AF;
      I2C1->CR1 |= I2C_CR1_STOP;
      return -1;
    }
    if (--t == 0) {                        // flag never appeared
      I2C1->CR1 |= I2C_CR1_STOP;
      return -2;
    }
  }
  return 0;
}

// Wait for the hardware to finish sending STOP
static void i2c_wait_stop(void)
{
  uint32_t t = I2C_TIMEOUT;
  while ((I2C1->CR1 & I2C_CR1_STOP) && --t) { }
}

// Write one byte to a device register
static int i2c_write_reg_raw(uint8_t addr, uint8_t reg, uint8_t value)
{
  I2C1->CR1 |= I2C_CR1_START;
  if (i2c_wait_sr1(I2C_SR1_SB)) return -1;
  I2C1->DR = addr;                          // address + write bit
  if (i2c_wait_sr1(I2C_SR1_ADDR)) return -2;
  (void)I2C1->SR2;                          // reading SR1 then SR2 clears ADDR
  I2C1->DR = reg;
  if (i2c_wait_sr1(I2C_SR1_TXE)) return -3;
  I2C1->DR = value;
  if (i2c_wait_sr1(I2C_SR1_BTF)) return -4;
  I2C1->CR1 |= I2C_CR1_STOP;
  i2c_wait_stop();
  return 0;
}

// Read len bytes starting at a device register (uses register auto-increment)
static int i2c_read_regs_raw(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
  // 1) Send the register address
  I2C1->CR1 |= I2C_CR1_START;
  if (i2c_wait_sr1(I2C_SR1_SB)) return -1;
  I2C1->DR = addr;
  if (i2c_wait_sr1(I2C_SR1_ADDR)) return -2;
  (void)I2C1->SR2;
  I2C1->DR = reg;
  if (i2c_wait_sr1(I2C_SR1_BTF)) return -3;

  // 2) Repeated START, then read
  I2C1->CR1 |= I2C_CR1_START;
  if (i2c_wait_sr1(I2C_SR1_SB)) return -4;
  I2C1->DR = addr | 1;                      // address + read bit

  if (len == 1) {                           // single-byte case from the reference manual
    if (i2c_wait_sr1(I2C_SR1_ADDR)) return -5;
    I2C1->CR1 &= ~I2C_CR1_ACK;              // NACK the only byte
    (void)I2C1->SR2;
    I2C1->CR1 |= I2C_CR1_STOP;
    if (i2c_wait_sr1(I2C_SR1_RXNE)) return -6;
    buf[0] = (uint8_t)I2C1->DR;
  } else {
    I2C1->CR1 |= I2C_CR1_ACK;               // ACK every byte except the last
    if (i2c_wait_sr1(I2C_SR1_ADDR)) return -5;
    (void)I2C1->SR2;
    for (uint8_t i = 0; i < len; i++) {
      if (i2c_wait_sr1(I2C_SR1_RXNE)) return -6;
      buf[i] = (uint8_t)I2C1->DR;
      if (i == len - 2) {                   // before the last byte arrives:
        I2C1->CR1 &= ~I2C_CR1_ACK;          //   NACK it
        I2C1->CR1 |= I2C_CR1_STOP;          //   and end the transfer after it
      }
    }
  }
  i2c_wait_stop();
  return 0;
}

// Public entry points: run the transaction, and if it failed, recover the bus once.
static int i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
  int rc = i2c_write_reg_raw(addr, reg, value);
  if (rc != 0) i2c_recover();
  return rc;
}

static int i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
  int rc = i2c_read_regs_raw(addr, reg, buf, len);
  if (rc != 0) i2c_recover();
  return rc;
}

/* ---------- LSM6DSOX ---------- */

// Software-reset the IMU: CTRL3_C (0x12) bit 0 = SW_RESET, self-clearing (LSM6DSOX datasheet,
// CTRL3_C register description; bit layout from memory, not re-checked against the PDF here).
// Waits at most ~10 ms for the bit to clear. Returns 0 on success.
static int imu_soft_reset(void)
{
  int rc = i2c_write_reg(LSM_ADDR, 0x12, 0x01);
  if (rc != 0) return rc;
  uint32_t t0 = HAL_GetTick();
  uint8_t v = 0x01;
  while (HAL_GetTick() - t0 < 10U) {
    if (i2c_read_regs_raw(LSM_ADDR, 0x12, &v, 1) == 0 && !(v & 0x01)) return 0;
  }
  i2c_recover();                          // reads kept failing: leave the bus clean for the caller
  return -10;
}

// Read gyro + accel in one 12-byte burst starting at OUTX_L_G (0x22)
static int imu_read(imu_t *m)
{
  uint8_t raw[12];
  if (i2c_read_regs(LSM_ADDR, 0x22, raw, 12) != 0) return -1;
  int16_t v[6];
  for (int i = 0; i < 6; i++)
    v[i] = (int16_t)(raw[2 * i] | (raw[2 * i + 1] << 8));   // little-endian
  m->gx = v[0] * 0.00875f;  m->gy = v[1] * 0.00875f;  m->gz = v[2] * 0.00875f;   // 8.75 mdps/LSB at 250 dps
  m->ax = v[3] * 0.000061f; m->ay = v[4] * 0.000061f; m->az = v[5] * 0.000061f;  // 0.061 mg/LSB at +/-2 g
  return 0;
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
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);                 // no buffering: every print appears immediately

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // enable DWT cycle counter for delay_5us()
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  printf("\r\nbalance_bot starting\r\n");
  printf("I2C init ok\r\n");                         // MX_I2C1_Init() returned (it halts in Error_Handler otherwise)

  // The IMU keeps its state across an MCU reset, so free the bus before the first transaction
  i2c_recover();
  printf("bus recovered\r\n");

  // Check the IMU is answering: WHO_AM_I (0x0F) should be 0x6C
  uint8_t id = 0;
  int err = i2c_read_regs(LSM_ADDR, 0x0F, &id, 1);
  printf("LSM6DSOX: err=%d, ID=0x%02X (expect 0x6C)\r\n", err, id);
  if (err != 0 || id != 0x6C) halt_with_error("IMU WHO_AM_I check failed", err);
  printf("WHO_AM_I ok\r\n");

  // Put the IMU in a known state, then configure it
  if ((err = imu_soft_reset()) != 0) halt_with_error("IMU soft reset failed", err);
  printf("IMU reset ok\r\n");

  if ((err = i2c_write_reg(LSM_ADDR, 0x12, 0x44)) != 0)   // CTRL3_C: block data update + auto-increment
    halt_with_error("IMU config write CTRL3_C failed", err);
  if ((err = i2c_write_reg(LSM_ADDR, 0x10, 0x50)) != 0)   // CTRL1_XL: 208 Hz, +/-2 g
    halt_with_error("IMU config write CTRL1_XL failed", err);
  if ((err = i2c_write_reg(LSM_ADDR, 0x11, 0x50)) != 0)   // CTRL2_G: 208 Hz, 250 dps
    halt_with_error("IMU config write CTRL2_G failed", err);
  HAL_Delay(100);
  printf("IMU config ok\r\n");

  // Gyro bias calibration: average 2 s of readings at rest
  printf("calibrating gyro, keep the board still...\r\n");
  imu_t m = {0};
  float bias_x = 0;
  for (int i = 0; i < 400; i++) {
    if (imu_read(&m) != 0) halt_with_error("IMU read failed during calibration", i);
    bias_x += m.gx;
    HAL_Delay(5);
  }
  bias_x /= 400.0f;

  // Starting angle from gravity
  if (imu_read(&m) != 0) halt_with_error("IMU read failed after calibration", -1);
  float acc_angle  = atan2f(m.ay, m.az) * RAD2DEG;   // tilt from gravity alone
  float gyro_angle = acc_angle;                      // tilt from gyro alone (shows drift)
  float angle      = acc_angle;                      // fused estimate
  uint32_t n = 0;

  HAL_TIM_Base_Start_IT(&htim6);         // start the 200 Hz loop

  // Motors + encoders: stopped at boot, driver enabled last
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  motor_set('A', 0);
  motor_set('B', 0);
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

  uint8_t  mode = 0;                     // index into mode_name
  uint8_t  lockout = 0;                  // ticks left before B1 is read again
  int32_t  prev_l = 0;
  int16_t  prev_r = 0;
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (loop_tick) {
      loop_tick = 0;
      GPIOA->BSRR = GPIO_PIN_5;                     // D13 high: loop work starts

      if (imu_read(&m) == 0) {
        float rate = m.gx - bias_x;                 // deg/s about X, bias removed
        acc_angle   = atan2f(m.ay, m.az) * RAD2DEG;
        gyro_angle += rate * DT;
        angle = ALPHA * (angle + rate * DT) + (1.0f - ALPHA) * acc_angle;
      } else {
        read_fails++;                               // keep last estimate; bus was already recovered
      }

      GPIOA->BSRR = (uint32_t)GPIO_PIN_5 << 16;     // D13 low: loop work done

      if (lockout) {
        lockout--;
      } else if (HAL_GPIO_ReadPin(BTN_PORT, BTN_PIN) == GPIO_PIN_RESET) {
        lockout = BTN_LOCKOUT;
        mode = (mode + 1) % NUM_MODES;
        apply_mode(mode);
        printf("mode %u: %s\r\n", mode, mode_name[mode]);
      }

      if (++n % 40 == 0) {                          // print 5 times per second
        int32_t l = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        int16_t r = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
        printf("m%u A %ld %+ld B %d %+d ov%lu rf%lu\r\n", mode,
               (long)l, (long)(int32_t)((uint32_t)l - (uint32_t)prev_l),
               r, (int16_t)(r - prev_r), overruns, read_fails);
        prev_l = l;
        prev_r = r;
      }
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4199;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 83;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 4999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, BIN2_Pin|BIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, AIN1_Pin|STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : BIN2_Pin BIN1_Pin */
  GPIO_InitStruct.Pin = BIN2_Pin|BIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : AIN1_Pin STBY_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin|STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : AIN2_Pin */
  GPIO_InitStruct.Pin = AIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AIN2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Called by the HAL every time TIM6 rolls over (every 5 ms)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    if (loop_tick) overruns++;   // previous tick not handled yet: loop too slow
    loop_tick = 1;
  }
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

  // Everything below is polling-only (no interrupts, no SysTick), so it works from any failure point
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin   = GPIO_PIN_5;                           // LD2
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uint32_t half_period = SystemCoreClock / 4U;    // toggle every 250 ms -> 2 Hz blink

  for (uint32_t n = 0; ; n++) {
    if ((n & 3U) == 0U)                           // once per second; no-op if the UART isn't initialised yet
      HAL_UART_Transmit(&huart2, (uint8_t *)"Error_Handler\r\n", 15, 50);
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    uint32_t t0 = DWT->CYCCNT;
    while ((DWT->CYCCNT - t0) < half_period) { }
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
