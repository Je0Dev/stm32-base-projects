/* USER CODE BEGIN Header */
/**
 * *****************************************************************************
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
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  MOTOR_STOP = 0,          /* Motor stopped (coils de-energized) */
  MOTOR_CW,                /* Continuous clockwise rotation */
  MOTOR_CCW,               /* Continuous counter-clockwise rotation */
  MOTOR_PENDULUM,          /* Swings CW then CCW equally with pause */
  MOTOR_BURST_CW,          /* Moves CW in bursts with pauses between */
  MOTOR_SHAKE,             /* Rapid short back-and-forth vibration */
  MOTOR_ASYM_SWEEP,        /* Button #1: Long CW sweep, short CCW pullback */
  MOTOR_SPEED_RAMP,        /* Button #2: Continuous CW ramping slow <-> fast */
  MOTOR_STEP_PAUSE_CCW,    /* Button #3: Crisp CCW clock-hand ticks + pause */
  MOTOR_BURST_SHAKE_PAUSE  /* Button #4: Double jiggle burst + pause */
} MotorMode_t;

typedef enum
{
  LED_OFF = 0,             /* All LEDs OFF */
  LED_GREEN_SOLID,         /* Green ON, Red OFF, LD2 ON */
  LED_RED_SOLID,           /* Red ON, Green OFF, LD2 OFF */
  LED_BOTH_SOLID,          /* Green + Red + LD2 all SOLID ON */
  LED_ALTERNATE,           /* Green and Red alternate blinking */
  LED_SYNC_BLINK,          /* Green, Red, and LD2 blink together */
  LED_RED_SOLID_GRN_BLK,   /* Water: Red SOLID ON, Green + LD2 blink */
  LED_RAMP_ALT,            /* LM393: Alternating blink that speeds up */
  LED_DOUBLE_FLASH,        /* LM393: Heartbeat double-flash pattern */
  LED_CHASE_3,             /* Button #1: Green -> LD2 -> Red wave */
  LED_STROBE_ALT_PAUSE,    /* Button #2: 2x Green/LD2 then 2x Red strobe */
  LED_GREEN_SOLID_RED_BLK, /* Button #3: Green + LD2 SOLID ON, Red blinks */
  LED_TRIPLE_RED_PULSE     /* Button #4: 3 quick Red flashes + pause */
} LedPattern_t;

typedef struct
{
  const char  *name;
  MotorMode_t  motor_mode;
  uint32_t     step_delay_ms;   /* Speed: 2 = Fast, 5 = Medium, 10-15 = Slow */
  uint32_t     swing_steps;     /* Steps per swing/burst (4096 = 1 full turn) */
  uint32_t     pause_ms;        /* Pause duration for burst/tick/pendulum modes */
  LedPattern_t led_pattern;
  uint32_t     led_interval_ms; /* Blink period in ms (smaller = faster) */
} ControlProfile_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Use 1400U if dry W= sits up to ~1000; lower to 500U if wet W= peaks around ~1000 */
#define WATER_THRESHOLD           1400U
#define WATER_HYSTERESIS          200U
#define WATER_MAX_SPAN            1000U   /* ADC span above threshold for full water speed */
#define W104_AO_DELTA             150U    /* Analog step change on A1 to trigger W104 */
#define SENSOR_DEBOUNCE_MS        350U
#define BTN_HOLD_TIME_MS          800U
#define ADC_POLL_INTERVAL_MS      40U
#define LOG_INTERVAL_MS           1000U

/* Profile indices */
#define PROF_STANDBY              0U
#define PROF_LM393_1              1U
#define PROF_LM393_2              2U
#define PROF_LM393_3              3U
#define PROF_W104_RIGHT_A         4U
#define PROF_W104_RIGHT_B         5U
#define PROF_W104_LEFT_A          6U
#define PROF_W104_LEFT_B          7U
#define PROF_WATER_ALERT          8U
#define PROF_BTN_1                9U
#define PROF_BTN_2                10U
#define PROF_BTN_3                11U
#define PROF_BTN_4                12U
#define PROF_COUNT                13U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* Button state */
#define BUTTON_RELEASED                    0U
#define BUTTON_PRESSED                     1U
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

__IO uint32_t BspButtonState = BUTTON_RELEASED;
ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN PV */
/* ============================================================================
 * CUSTOMIZE SPEEDS, MOTOR ROTATIONS, AND LED PATTERNS HERE
 * step_delay_ms: 2 (fastest safe for 28BYJ-48) .. 15 (slow)
 * ============================================================================ */
static const ControlProfile_t profiles[PROF_COUNT] = {
  /* 0: Standby / Safe Stop (Button Hold) */
  { "STANDBY (ALL OFF)",       MOTOR_STOP,              10U,   0U,   0U, LED_OFF,                 500U },

  /* 1-3: LM393 Module (D7 / PA8) - cycles on each trigger/flip */
  { "LM393 #1: Fast CW Ramp",  MOTOR_CW,                 2U,   0U,   0U, LED_RAMP_ALT,            400U },
  { "LM393 #2: Med Pendulum",  MOTOR_PENDULUM,           5U, 512U, 150U, LED_SYNC_BLINK,          180U },
  { "LM393 #3: Slow Burst",    MOTOR_BURST_CW,          10U, 256U, 350U, LED_DOUBLE_FLASH,        120U },

  /* 4-7: W104 Module (AO on A1 / PA1, plus DO backup on D2 / PA10) */
  { "W104 RIGHT A: Fast CW",   MOTOR_CW,                 2U,   0U,   0U, LED_GREEN_SOLID,         200U },
  { "W104 RIGHT B: Med CW",    MOTOR_CW,                 5U,   0U,   0U, LED_ALTERNATE,           100U },
  { "W104 LEFT A: Fast CCW",   MOTOR_CCW,                2U,   0U,   0U, LED_RED_SOLID,           200U },
  { "W104 LEFT B: Slow CCW",   MOTOR_CCW,               10U,   0U,   0U, LED_BOTH_SOLID,          200U },

  /* 8: Water Sensor (A0 / PA0) - speed & blink rate scale dynamically when wet */
  { "WATER: Dynamic Shake",    MOTOR_SHAKE,              6U,  96U,   0U, LED_RED_SOLID_GRN_BLK,   250U },

  /* 9-12: Dedicated Button States (B1 / PC13 or External PA7) */
  { "BTN #1: Wave Sweep",      MOTOR_ASYM_SWEEP,         4U, 768U,   0U, LED_CHASE_3,             160U },
  { "BTN #2: Speed Wave CW",   MOTOR_SPEED_RAMP,         2U,  64U,   0U, LED_STROBE_ALT_PAUSE,     90U },
  { "BTN #3: Reverse Tick",    MOTOR_STEP_PAUSE_CCW,     3U, 128U, 400U, LED_GREEN_SOLID_RED_BLK, 220U },
  { "BTN #4: Pulse Jiggle",    MOTOR_BURST_SHAKE_PAUSE,  3U,  80U, 500U, LED_TRIPLE_RED_PULSE,    100U }
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static void Log_Init(void);
static void Log_Print(const char *fmt, ...);
static void Stepper_CoilsOff(void);
static void Stepper_SingleStep(int dir);
static void Stepper_Update(uint32_t now, const ControlProfile_t *p, uint8_t reset);
static void Led_Set(uint8_t green, uint8_t red, uint8_t ld2);
static void Led_Update(uint32_t now, const ControlProfile_t *p, uint8_t reset);
static uint32_t ADC_Read_Channel(uint32_t channel);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 8-step half-step sequence for smooth 28BYJ-48 rotation */
static const uint8_t step_seq[8][4] = {
  {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
  {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}
};

/* Direct USART2 TX init over ST-LINK USB Virtual COM Port at 115200 baud */
static void Log_Init(void)
{
  __HAL_RCC_USART2_CLK_ENABLE();
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

  USART2->CR1 = 0U;
  USART2->CR2 = 0U;
  USART2->CR3 = 0U;
  USART2->BRR = (pclk1 + (115200U / 2U)) / 115200U;
  USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void Log_Print(const char *fmt, ...)
{
  char buf[160];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }
  if (len >= (int)sizeof(buf))
  {
    len = (int)sizeof(buf) - 1;
  }

  for (int i = 0; i < len; i++)
  {
    while ((USART2->SR & USART_SR_TXE) == 0U)
    {
    }
    USART2->DR = (uint8_t)buf[i];
  }
}

static void Stepper_CoilsOff(void)
{
  HAL_GPIO_WritePin(STEP_IN1_GPIO_Port, STEP_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN2_GPIO_Port, STEP_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN3_GPIO_Port, STEP_IN3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN4_GPIO_Port, STEP_IN4_Pin, GPIO_PIN_RESET);
}

static void Stepper_SingleStep(int dir)
{
  static int step_idx = 0;
  step_idx = (step_idx + dir + 8) % 8;

  HAL_GPIO_WritePin(STEP_IN1_GPIO_Port, STEP_IN1_Pin, step_seq[step_idx][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN2_GPIO_Port, STEP_IN2_Pin, step_seq[step_idx][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN3_GPIO_Port, STEP_IN3_Pin, step_seq[step_idx][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STEP_IN4_GPIO_Port, STEP_IN4_Pin, step_seq[step_idx][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Non-blocking stepper engine: runs continuously alongside LED patterns */
static void Stepper_Update(uint32_t now, const ControlProfile_t *p, uint8_t reset)
{
  static uint32_t last_step_tick = 0U;
  static uint32_t step_count = 0U;
  static int cur_dir = 1;
  static uint8_t in_pause = 0U;
  static uint32_t pause_start = 0U;
  static uint32_t dyn_delay = 12U;
  static int ramp_dir = -1;
  static uint8_t jiggle_leg = 0U;

  if (reset)
  {
    last_step_tick = now;
    step_count = 0U;
    cur_dir = 1;
    in_pause = 0U;
    dyn_delay = 12U;
    ramp_dir = -1;
    jiggle_leg = 0U;
    if (p->motor_mode == MOTOR_STOP)
    {
      Stepper_CoilsOff();
    }
  }

  if (p->motor_mode == MOTOR_STOP)
  {
    Stepper_CoilsOff();
    return;
  }

  if (in_pause)
  {
    if ((now - pause_start) >= p->pause_ms)
    {
      in_pause = 0U;
      step_count = 0U;
      last_step_tick = now;
    }
    return;
  }

  uint32_t delay_ms = (p->motor_mode == MOTOR_SPEED_RAMP) ? dyn_delay : p->step_delay_ms;
  if (delay_ms < 2U)
  {
    delay_ms = 2U;
  }
  if ((now - last_step_tick) < delay_ms)
  {
    return;
  }
  last_step_tick = now;

  switch (p->motor_mode)
  {
    case MOTOR_CW:
      Stepper_SingleStep(1);
      break;

    case MOTOR_CCW:
      Stepper_SingleStep(-1);
      break;

    case MOTOR_PENDULUM:
      Stepper_SingleStep(cur_dir);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        cur_dir = -cur_dir;
        step_count = 0U;
        if (p->pause_ms > 0U)
        {
          in_pause = 1U;
          pause_start = now;
          Stepper_CoilsOff();
        }
      }
      break;

    case MOTOR_BURST_CW:
      Stepper_SingleStep(1);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        step_count = 0U;
        in_pause = 1U;
        pause_start = now;
        Stepper_CoilsOff();
      }
      break;

    case MOTOR_SHAKE:
      Stepper_SingleStep(cur_dir);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        cur_dir = -cur_dir;
        step_count = 0U;
      }
      break;

    case MOTOR_ASYM_SWEEP:
    {
      uint32_t target = (cur_dir > 0) ? p->swing_steps : (p->swing_steps / 3U);
      if (target == 0U)
      {
        target = 1U;
      }
      Stepper_SingleStep(cur_dir);
      step_count++;
      if (step_count >= target)
      {
        cur_dir = -cur_dir;
        step_count = 0U;
      }
      break;
    }

    case MOTOR_SPEED_RAMP:
      Stepper_SingleStep(1);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        step_count = 0U;
        if (ramp_dir < 0)
        {
          if (dyn_delay > 2U)
          {
            dyn_delay--;
          }
          else
          {
            ramp_dir = 1;
          }
        }
        else
        {
          if (dyn_delay < 12U)
          {
            dyn_delay++;
          }
          else
          {
            ramp_dir = -1;
          }
        }
      }
      break;

    case MOTOR_STEP_PAUSE_CCW:
      Stepper_SingleStep(-1);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        step_count = 0U;
        in_pause = 1U;
        pause_start = now;
        Stepper_CoilsOff();
      }
      break;

    case MOTOR_BURST_SHAKE_PAUSE:
      Stepper_SingleStep(cur_dir);
      step_count++;
      if (step_count >= p->swing_steps)
      {
        cur_dir = -cur_dir;
        step_count = 0U;
        jiggle_leg++;
        if (jiggle_leg >= 4U)
        {
          jiggle_leg = 0U;
          in_pause = 1U;
          pause_start = now;
          Stepper_CoilsOff();
        }
      }
      break;

    default:
      Stepper_CoilsOff();
      break;
  }
}

static void Led_Set(uint8_t green, uint8_t red, uint8_t ld2)
{
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
  if (ld2)
  {
    BSP_LED_On(LED2);
  }
  else
  {
    BSP_LED_Off(LED2);
  }
}

/* Non-blocking LED pattern engine */
static void Led_Update(uint32_t now, const ControlProfile_t *p, uint8_t reset)
{
  static uint32_t last_led_tick = 0U;
  static uint8_t phase = 0U;
  static uint32_t ramp_delay = 400U;
  static uint8_t fast_hold_count = 0U;

  if (reset)
  {
    phase = 0U;
    last_led_tick = now;
    ramp_delay = p->led_interval_ms;
    fast_hold_count = 0U;
  }

  /* Static ON/OFF modes update immediately */
  switch (p->led_pattern)
  {
    case LED_OFF:
      Led_Set(0U, 0U, 0U);
      return;
    case LED_GREEN_SOLID:
      Led_Set(1U, 0U, 1U);
      return;
    case LED_RED_SOLID:
      Led_Set(0U, 1U, 0U);
      return;
    case LED_BOTH_SOLID:
      Led_Set(1U, 1U, 1U);
      return;
    default:
      break;
  }

  uint32_t interval = (p->led_pattern == LED_RAMP_ALT) ? ramp_delay : p->led_interval_ms;
  if (!reset && ((now - last_led_tick) < interval))
  {
    return;
  }
  last_led_tick = now;

  switch (p->led_pattern)
  {
    case LED_ALTERNATE:
      phase = !phase;
      Led_Set(phase, !phase, phase);
      break;

    case LED_SYNC_BLINK:
      phase = !phase;
      Led_Set(phase, phase, phase);
      break;

    case LED_RED_SOLID_GRN_BLK:
      phase = !phase;
      Led_Set(phase, 1U, phase);
      break;

    case LED_RAMP_ALT:
      phase = !phase;
      Led_Set(phase, !phase, phase);
      if (ramp_delay > 65U)
      {
        ramp_delay -= 25U;
      }
      else
      {
        ramp_delay = 45U;
        fast_hold_count++;
        if (fast_hold_count >= 12U)
        {
          ramp_delay = p->led_interval_ms;
          fast_hold_count = 0U;
        }
      }
      break;

    case LED_DOUBLE_FLASH:
      switch (phase)
      {
        case 0U: Led_Set(1U, 0U, 1U); break;
        case 1U: Led_Set(0U, 0U, 0U); break;
        case 2U: Led_Set(1U, 0U, 1U); break;
        case 3U: Led_Set(0U, 0U, 0U); break;
        case 4U: Led_Set(0U, 1U, 0U); break;
        default: Led_Set(0U, 0U, 0U); break;
      }
      phase = (phase + 1U) % 6U;
      break;

        case LED_CHASE_3:
          switch (phase)
          {
            case 0U: Led_Set(1U, 0U, 0U); break;
            case 1U: Led_Set(0U, 0U, 1U); break;
            case 2U: Led_Set(0U, 1U, 0U); break;
            default: Led_Set(0U, 0U, 0U); break;
          }
          phase = (phase + 1U) % 4U;
          break;

            case LED_STROBE_ALT_PAUSE:
              switch (phase)
              {
                case 0U:
                case 2U: Led_Set(1U, 0U, 1U); break;
                case 5U:
                case 7U: Led_Set(0U, 1U, 0U); break;
                default: Led_Set(0U, 0U, 0U); break;
              }
              phase = (phase + 1U) % 10U;
              break;

                case LED_GREEN_SOLID_RED_BLK:
                  phase = !phase;
                  Led_Set(1U, phase, 1U);
                  break;

                case LED_TRIPLE_RED_PULSE:
                  if ((phase == 0U) || (phase == 2U) || (phase == 4U))
                  {
                    Led_Set(0U, 1U, 0U);
                  }
                  else
                  {
                    Led_Set(0U, 0U, 0U);
                  }
                  phase = (phase + 1U) % 10U;
                  break;

                default:
                  break;
  }
}

/* Average 4 ADC samples quickly for stable analog readings without slowing stepper */
static uint32_t ADC_Read_Channel(uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = channel;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  uint32_t sum = 0U;
  for (uint8_t i = 0U; i < 4U; i++)
  {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    sum += HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }
  return sum / 4U;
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
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  Log_Init();
  Log_Print("\r\n=== STM32 3-Sensor + 4-Button-Mode Controller ===\r\n");

  uint8_t active_idx = PROF_STANDBY;
  uint8_t saved_idx = PROF_STANDBY;
  ControlProfile_t active_profile = profiles[PROF_STANDBY];
  uint8_t profile_changed = 1U;

  uint8_t lm393_cycle = 0U;
  uint8_t w104_right_toggle = 0U;
  uint8_t w104_left_toggle = 0U;
  uint8_t btn_cycle = 0U;
  uint8_t water_wet = 0U;
  uint32_t water_val = 0U;

  uint8_t btn_was_down = 0U;
  uint8_t btn_hold_fired = 0U;
  uint32_t btn_press_start = 0U;

  uint32_t last_adc_tick = 0U;
  uint32_t last_lm393_tick = 0U;
  uint32_t last_w104_tick = 0U;
  uint32_t last_log_tick = 0U;
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* USER CODE BEGIN BSP */
  /* 1.5-second boot LED verification: Red + Green + LD2 ON */
  Led_Set(1U, 1U, 1U);
  HAL_Delay(1500);
  Led_Set(0U, 0U, 0U);

  /* Capture initial baselines for LM393 (D7), W104 DO (D2), and W104 AO (A1) */
  GPIO_PinState lm393_prev = HAL_GPIO_ReadPin(SENSOR_LM393_GPIO_Port, SENSOR_LM393_Pin);
  GPIO_PinState w104_prev = HAL_GPIO_ReadPin(SENSOR_W104_GPIO_Port, SENSOR_W104_Pin);
  uint32_t w104_ao_ref = ADC_Read_Channel(ADC_CHANNEL_1);
  uint32_t w104_ao_val = w104_ao_ref;

  Log_Print("[BOOT] Ready! LM393=%u | W104_DO=%u | W104_AO_ref=%lu | WATER_TH=%u\r\n",
            (unsigned int)lm393_prev, (unsigned int)w104_prev,
            (unsigned long)w104_ao_ref, (unsigned int)WATER_THRESHOLD);
  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    BspButtonState = BUTTON_RELEASED;

    /* 1. MODULE 1: LM393 (D7 / PA8) - cycles through 3 LM393-only profiles */
    GPIO_PinState lm393_now = HAL_GPIO_ReadPin(SENSOR_LM393_GPIO_Port, SENSOR_LM393_Pin);
    if ((lm393_now != lm393_prev) && ((now - last_lm393_tick) >= SENSOR_DEBOUNCE_MS))
    {
      lm393_prev = lm393_now;
      last_lm393_tick = now;

      active_idx = (uint8_t)(PROF_LM393_1 + lm393_cycle);
      lm393_cycle = (lm393_cycle + 1U) % 3U;
      active_profile = profiles[active_idx];
      profile_changed = 1U;
      Log_Print("[LM393] Switched -> %s\r\n", active_profile.name);
    }

    /* 2. MODULE 2 (Backup): W104 Digital DO (D2 / PA10) */
    GPIO_PinState w104_now = HAL_GPIO_ReadPin(SENSOR_W104_GPIO_Port, SENSOR_W104_Pin);
    if ((w104_now != w104_prev) && ((now - last_w104_tick) >= SENSOR_DEBOUNCE_MS))
    {
      w104_prev = w104_now;
      last_w104_tick = now;

      if (w104_now == GPIO_PIN_SET)
      {
        active_idx = w104_right_toggle ? PROF_W104_RIGHT_B : PROF_W104_RIGHT_A;
        w104_right_toggle = !w104_right_toggle;
      }
      else
      {
        active_idx = w104_left_toggle ? PROF_W104_LEFT_B : PROF_W104_LEFT_A;
        w104_left_toggle = !w104_left_toggle;
      }
      active_profile = profiles[active_idx];
      profile_changed = 1U;
      Log_Print("[W104-DO] Switched -> %s\r\n", active_profile.name);
    }

    /* 3. ANALOG POLL: Water Sensor (A0 / PA0) + W104 Analog AO (A1 / PA1) */
    if ((now - last_adc_tick) >= ADC_POLL_INTERVAL_MS)
    {
      last_adc_tick = now;

      /* 3A. W104 Analog AO (A1) */
      w104_ao_val = ADC_Read_Channel(ADC_CHANNEL_1);
      if ((now - last_w104_tick) >= SENSOR_DEBOUNCE_MS)
      {
        if ((w104_ao_val > w104_ao_ref) && ((w104_ao_val - w104_ao_ref) >= W104_AO_DELTA))
        {
          w104_ao_ref = w104_ao_val;
          last_w104_tick = now;
          active_idx = w104_right_toggle ? PROF_W104_RIGHT_B : PROF_W104_RIGHT_A;
          w104_right_toggle = !w104_right_toggle;
          active_profile = profiles[active_idx];
          profile_changed = 1U;
          Log_Print("[W104-AO] UP (ADC=%lu) -> %s\r\n",
                    (unsigned long)w104_ao_val, active_profile.name);
        }
        else if ((w104_ao_ref > w104_ao_val) && ((w104_ao_ref - w104_ao_val) >= W104_AO_DELTA))
        {
          w104_ao_ref = w104_ao_val;
          last_w104_tick = now;
          active_idx = w104_left_toggle ? PROF_W104_LEFT_B : PROF_W104_LEFT_A;
          w104_left_toggle = !w104_left_toggle;
          active_profile = profiles[active_idx];
          profile_changed = 1U;
          Log_Print("[W104-AO] DOWN (ADC=%lu) -> %s\r\n",
                    (unsigned long)w104_ao_val, active_profile.name);
        }
      }

      /* 3B. Water Sensor (A0): dynamic speed & blink when wet */
      water_val = ADC_Read_Channel(ADC_CHANNEL_0);
      if (!water_wet && (water_val > WATER_THRESHOLD))
      {
        water_wet = 1U;
        saved_idx = active_idx;
        active_idx = PROF_WATER_ALERT;
        active_profile = profiles[PROF_WATER_ALERT];
        profile_changed = 1U;
        Log_Print("[WATER] WET (ADC=%lu) -> %s\r\n", (unsigned long)water_val, active_profile.name);
      }
      else if (water_wet && (water_val < (WATER_THRESHOLD - WATER_HYSTERESIS)))
      {
        water_wet = 0U;
        active_idx = saved_idx;
        active_profile = profiles[active_idx];
        profile_changed = 1U;
        Log_Print("[WATER] DRY (ADC=%lu) -> Restored %s\r\n", (unsigned long)water_val, active_profile.name);
      }

      if (water_wet && (active_idx == PROF_WATER_ALERT))
      {
        uint32_t excess = (water_val > WATER_THRESHOLD) ? (water_val - WATER_THRESHOLD) : 0U;
        if (excess > WATER_MAX_SPAN)
        {
          excess = WATER_MAX_SPAN;
        }
        active_profile.step_delay_ms   = 10U - ((excess * 8U) / WATER_MAX_SPAN);
        active_profile.led_interval_ms = 350U - ((excess * 280U) / WATER_MAX_SPAN);
      }
    }

    /* 4. BUTTON (Blue B1 on PC13 or External on PA7):
     *    Short Press -> cycles 4 unique Button-only states (BTN #1 .. BTN #4)
     *    Hold (0.8s) -> STANDBY (Motor & LEDs OFF) */
    uint8_t btn_down = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) ||
    (HAL_GPIO_ReadPin(BTN_ACTION_GPIO_Port, BTN_ACTION_Pin) == GPIO_PIN_RESET);

    if (btn_down && !btn_was_down)
    {
      btn_press_start = now;
      btn_hold_fired = 0U;
    }
    else if (btn_down && !btn_hold_fired && ((now - btn_press_start) >= BTN_HOLD_TIME_MS))
    {
      btn_hold_fired = 1U;
      active_idx = PROF_STANDBY;
      active_profile = profiles[PROF_STANDBY];
      profile_changed = 1U;
      Log_Print("[BTN] HOLD -> STANDBY (Motor & LEDs OFF)\r\n");
    }
    else if (!btn_down && btn_was_down)
    {
      if (!btn_hold_fired && ((now - btn_press_start) >= 40U))
      {
        active_idx = (uint8_t)(PROF_BTN_1 + btn_cycle);
        btn_cycle = (btn_cycle + 1U) % 4U;
        active_profile = profiles[active_idx];
        profile_changed = 1U;
        Log_Print("[BTN] SHORT -> %s\r\n", active_profile.name);
      }
    }
    btn_was_down = btn_down;

    /* 5. Update Stepper Motor & LEDs concurrently (non-blocking) */
    Stepper_Update(now, &active_profile, profile_changed);
    Led_Update(now, &active_profile, profile_changed);
    profile_changed = 0U;

    /* 6. Compact Serial Status Log */
    if ((now - last_log_tick) >= LOG_INTERVAL_MS)
    {
      last_log_tick = now;
      Log_Print("[STAT] Mode=%u (%s) | W=%lu | W104_AO=%lu (ref=%lu) | DO=%u | LM=%u\r\n",
                (unsigned int)active_idx, active_profile.name,
                (unsigned long)water_val, (unsigned long)w104_ao_val,
                (unsigned long)w104_ao_ref, (unsigned int)w104_now, (unsigned int)lm393_now);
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
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
   */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END ADC1_Init 2 */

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
  HAL_GPIO_WritePin(GPIOB, STEP_IN4_Pin|STEP_IN1_Pin|STEP_IN3_Pin|STEP_IN2_Pin
  |LED_GREEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : USART_TX_Pin USART_RX_Pin */
  GPIO_InitStruct.Pin = USART_TX_Pin|USART_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_ACTION_Pin SENSOR_LM393_Pin SENSOR_VIB_Pin SENSOR_W104_Pin */
  GPIO_InitStruct.Pin = BTN_ACTION_Pin|SENSOR_LM393_Pin|SENSOR_VIB_Pin|SENSOR_W104_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : STEP_IN4_Pin STEP_IN1_Pin STEP_IN3_Pin STEP_IN2_Pin
   L*ED_GREEN_Pin */
  GPIO_InitStruct.Pin = STEP_IN4_Pin|STEP_IN1_Pin|STEP_IN3_Pin|STEP_IN2_Pin
  |LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_RED_Pin */
  GPIO_InitStruct.Pin = LED_RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_RED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Keep pull-up ONLY on BTN_ACTION (PA7); PA8 (LM393) and PA10 (W104) stay NOPULL for 5V inputs */
  GPIO_InitStruct.Pin = BTN_ACTION_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_ACTION_GPIO_Port, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief EXTI line detection callbacks
 * @param GPIO_Pin: Specifies the pins connected EXTI line
 * @retval None
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin==USER_BUTTON_PIN)
  {
    BspButtonState = BUTTON_PRESSED;
  }
}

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
void assert_failed(uint8_t *file, uint8_t *line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
   ex: printf("Wrong param*eters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
