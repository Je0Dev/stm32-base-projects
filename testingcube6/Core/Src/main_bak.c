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
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    MODE_MANUAL_BOOST = 0,  // Static active_mask LEDs + fast blinking fast_mask LEDs
    MODE_CHASER,            // Single LED shifts Left-to-Right or Right-to-Left
    MODE_PINGPONG,          // Knight Rider bounce (0->1->2->3->2->1)
    MODE_BINARY,            // 4-bit binary counter (0..15)
    MODE_BREATHING,         // Smooth PWM fade in/out on active LEDs
    MODE_ALTERNATE,         // Alternating pairs (1&3 vs 2&4, or custom mask)
    MODE_COUNT
} LedMode_t;

typedef enum {
    RELAY_MODE_MANUAL = 0,  // Controlled directly by keypad/IR/PIN
    RELAY_MODE_SYNC_CLICK,  // Clicks rhythmically on every TIM7 step
    RELAY_MODE_SPEED_AUTO   // Turns ON automatically when TIM7 ARR <= 600 (60 ms)
} RelayMode_t;

typedef struct {
    LedMode_t   mode;
    RelayMode_t relay_mode;
    uint8_t     direction;       // 0 = L->R / Up, 1 = R->L / Down
    uint8_t     active_mask;     // Bitmask bits 0..3 for LED 1..4
    uint8_t     fast_mask;       // LEDs that blink rapidly in MODE_MANUAL_BOOST
    uint16_t    step_period;     // TIM7->ARR (0.1 ms units; default 1999 = 200 ms)
    uint16_t    tim7_psc;        // TIM7->PSC (default 8999 = 10 kHz tick)
    uint16_t    tim3_psc;        // TIM3->PSC (89 = 1 kHz PWM, 8999 = 10 Hz strobe)
    uint16_t    brightness;      // TIM3->CCR duty cycle (0..999)
    uint8_t     paused;          // 1 = TIM7 stopped
    uint8_t     keypad_page;     // 0 = Page 1 (Control), 1 = Page 2 (Timer Lab)
    uint8_t     relay_state;     // Current ON/OFF state
    uint32_t    relay_off_tick;  // Non-zero when one-shot relay timer is active
} SystemState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Relay polarity: Songle SRD-05VDC-SL-C optocoupler modules are typically active-LOW.
 * Change to 0 if your specific board activates on HIGH. */
#define RELAY_ACTIVE_LOW    1
#define RELAY_PORT          GPIOA
#define RELAY_PIN           GPIO_PIN_8

/* Keypad PIN to toggle the relay on Page 2 (press '*' then type 4 digits) */
#define SECRET_PIN          1234

/* Default NEC command bytes for common 17-key / 21-key IR kit remotes.
 * Values vary across remote models -- inspect 'dbg_last_ir_cmd' in STM32CubeIDE
 * Live Expressions to confirm and adjust any keys that differ on your remote. */
#define IR_CMD_1            0x45
#define IR_CMD_2            0x46
#define IR_CMD_3            0x47
#define IR_CMD_4            0x44
#define IR_CMD_5            0x40
#define IR_CMD_6            0x43
#define IR_CMD_7            0x07
#define IR_CMD_8            0x15
#define IR_CMD_9            0x09
#define IR_CMD_0            0x19
#define IR_CMD_STAR         0x16
#define IR_CMD_HASH         0x0D
#define IR_CMD_UP           0x18
#define IR_CMD_DOWN         0x52
#define IR_CMD_LEFT         0x08
#define IR_CMD_RIGHT        0x5A
#define IR_CMD_OK           0x1C
/* USER CODE END PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* Button state */
#define BUTTON_RELEASED                    0U
#define BUTTON_PRESSED                     1U
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

__IO uint32_t BspButtonState = BUTTON_RELEASED;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim7;

/* USER CODE BEGIN PV */
volatile SystemState_t sys = {
    .mode           = MODE_CHASER,
    .relay_mode     = RELAY_MODE_MANUAL,
    .direction      = 0,
    .active_mask    = 0x0F,
    .fast_mask      = 0x00,
    .step_period    = 1999,
    .tim7_psc       = 8999,
    .tim3_psc       = 89,
    .brightness     = 800,
    .paused         = 0,
    .keypad_page    = 0,
    .relay_state    = 0,
    .relay_off_tick = 0
};

volatile uint32_t dbg_edge_count     = 0;
volatile uint32_t dbg_max_dt         = 0;
volatile uint32_t dbg_last_edge_tick = 0;

/* --- Watch these variables in STM32CubeIDE Live Expressions to map your remote --- */
volatile uint32_t dbg_last_ir_frame = 0;
volatile uint8_t  dbg_last_ir_cmd   = 0;

/* IR NEC ISR state */
volatile uint32_t ir_last_edge_us   = 0;
volatile uint32_t ir_shift_reg      = 0;
volatile uint8_t  ir_bit_index      = 0;
volatile uint8_t  ir_receiving      = 0;
volatile uint8_t  ir_cmd_ready      = 0;
volatile uint8_t  ir_repeat_ready   = 0;
volatile uint8_t  ir_rx_cmd         = 0;
volatile uint8_t  ir_last_valid_cmd = 0;

/* IR Combo parser state */
static uint32_t combo_buffer        = 0;
static uint8_t  combo_digits        = 0;
static uint32_t combo_last_tick     = 0;

/* TIM7 step trigger flag (set in ISR, consumed in main loop) */
volatile uint8_t tim7_step_flag     = 0;

/* Animation indices */
static uint8_t  anim_pos            = 0;
static int8_t   pingpong_dir        = 1;
static uint8_t  binary_val          = 0;
static uint8_t  toggle_phase        = 0;
static int16_t  breath_val          = 0;
static int8_t   breath_dir          = 1;
static uint32_t last_breath_tick    = 0;

/* 4x4 Keypad mapping (matches PA1,PA4,PC1,PC0 rows and PB8,PB9,PB6,PC7 cols) */
static GPIO_TypeDef* const ROW_PORTS[4] = { GPIOA, GPIOA, GPIOC, GPIOC };
static const uint16_t      ROW_PINS[4]  = { GPIO_PIN_1, GPIO_PIN_4, GPIO_PIN_1, GPIO_PIN_0 };
static GPIO_TypeDef* const COL_PORTS[4] = { GPIOB, GPIOB, GPIOB, GPIOC };
static const uint16_t      COL_PINS[4]  = { GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_6, GPIO_PIN_7 };

/* Replace KEYMAP and last_key_state in USER CODE BEGIN PV */
static const uint8_t KEYMAP[4][4] = {
    {  1,  2,  3,  4 }, // S1  .. S4
    {  5,  6,  7,  8 }, // S5  .. S8
    {  9, 10, 11, 12 }, // S9  .. S12
    { 13, 14, 15, 16 }  // S13 .. S16
};

static uint8_t  last_key_state = 0;
static uint32_t last_scan_tick = 0;

/* Keypad debounce & PIN entry state */
//static uint8_t  pin_mode            = 0;
//static uint16_t pin_buffer          = 0;
//static uint8_t  pin_digits          = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM7_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */
/* Place at the top of USER CODE BEGIN 0 */
static void UART_Print(const char *fmt, ...) {
    char buf[96];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len > 0) {
        if (len >= (int)sizeof(buf)) len = (int)sizeof(buf) - 1;
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 50);
    }
}
/* ==================== HARDWARE OUTPUT HELPERS ==================== */

static void Relay_Set(uint8_t on) {
    sys.relay_state = on ? 1 : 0;
    #if RELAY_ACTIVE_LOW
    HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    #else
    HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    #endif
}

static void Relay_Toggle(void) {
    sys.relay_off_tick = 0;
    Relay_Set(!sys.relay_state);
}

static void Relay_Pulse_Ms(uint32_t duration_ms) {
    Relay_Set(1);
    sys.relay_off_tick = HAL_GetTick() + duration_ms;
    if (sys.relay_off_tick == 0) sys.relay_off_tick = 1;
}

static void LED_Set_Duty(uint8_t idx, uint16_t duty) {
    if (duty > 999) duty = 999;
    switch (idx) {
        case 0: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty); break;
        case 1: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty); break;
        case 2: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty); break;
        case 3: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty); break;
        default: break;
    }
}

static void LED_Write_Mask(uint8_t mask, uint16_t duty) {
    for (uint8_t i = 0; i < 4; i++) {
        LED_Set_Duty(i, (mask & (1U << i)) ? duty : 0);
    }
}

static void LED_Blink_Ack(uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        LED_Write_Mask(0x0F, 999);
        HAL_Delay(70);
        LED_Write_Mask(0x00, 0);
        HAL_Delay(70);
    }
}

/* ==================== HARDWARE TIMER CONTROLS ==================== */

static void Set_TIM7_Period(uint16_t arr) {
    if (arr < 150)   arr = 150;
    if (arr > 20000) arr = 20000;
    sys.step_period = arr;
    __HAL_TIM_SET_AUTORELOAD(&htim7, arr);
    if (__HAL_TIM_GET_COUNTER(&htim7) >= arr) {
        __HAL_TIM_SET_COUNTER(&htim7, 0);
    }
}

static void Set_TIM7_Prescaler(uint16_t psc) {
    if (psc < 899)   psc = 899;
    if (psc > 44999) psc = 44999;
    sys.tim7_psc = psc;
    __HAL_TIM_SET_PRESCALER(&htim7, psc);
    TIM7->EGR = TIM_EGR_UG;
}

static void Set_TIM3_Prescaler(uint16_t psc) {
    sys.tim3_psc = psc;
    __HAL_TIM_SET_PRESCALER(&htim3, psc);
    TIM3->EGR = TIM_EGR_UG;
}

static void Set_TIM7_Paused(uint8_t pause) {
    sys.paused = pause ? 1 : 0;
    if (sys.paused) {
        HAL_TIM_Base_Stop_IT(&htim7);
    } else {
        HAL_TIM_Base_Start_IT(&htim7);
    }
}

static void Speed_Faster(void) {
    uint16_t next = (uint16_t)((sys.step_period * 4U) / 5U);
    if (next == sys.step_period && next > 150) next -= 50;
    Set_TIM7_Period(next);
}

static void Speed_Slower(void) {
    uint16_t next = (uint16_t)((sys.step_period * 5U) / 4U);
    if (next == sys.step_period) next += 100;
    Set_TIM7_Period(next);
}

static void Cycle_Brightness(void) {
    if      (sys.brightness < 250) sys.brightness = 400;
    else if (sys.brightness < 600) sys.brightness = 750;
    else if (sys.brightness < 900) sys.brightness = 999;
    else                           sys.brightness = 150;
}

static void Reset_Defaults(void) {
    sys.mode        = MODE_CHASER;
    sys.relay_mode  = RELAY_MODE_MANUAL;
    sys.direction   = 0;
    sys.active_mask = 0x0F;
    sys.fast_mask   = 0x00;
    sys.brightness  = 800;
    Set_TIM7_Prescaler(8999);
    Set_TIM7_Period(1999);
    Set_TIM3_Prescaler(89);
    Set_TIM7_Paused(0);
}

/* ==================== LED PATTERN ENGINE ==================== */

static void Advance_Pattern_Step(void) {
    toggle_phase ^= 1;

    switch (sys.mode) {
        case MODE_MANUAL_BOOST: {
            uint8_t out_mask = sys.active_mask;
            if (!toggle_phase) {
                out_mask &= (uint8_t)(~sys.fast_mask);
            }
            LED_Write_Mask(out_mask, sys.brightness);
            break;
        }

        case MODE_CHASER: {
            if (sys.direction == 0) {
                anim_pos = (anim_pos + 1U) & 0x03U;
            } else {
                anim_pos = (anim_pos == 0U) ? 3U : (anim_pos - 1U);
            }
            LED_Write_Mask((uint8_t)((1U << anim_pos) & sys.active_mask), sys.brightness);
            break;
        }

        case MODE_PINGPONG: {
            int8_t next = (int8_t)anim_pos + pingpong_dir;
            if (next >= 3) { next = 3; pingpong_dir = -1; }
            else if (next <= 0) { next = 0; pingpong_dir = 1; }
            anim_pos = (uint8_t)next;
            LED_Write_Mask((uint8_t)((1U << anim_pos) & sys.active_mask), sys.brightness);
            break;
        }

        case MODE_BINARY: {
            if (sys.direction == 0) binary_val = (binary_val + 1U) & 0x0FU;
            else                    binary_val = (binary_val - 1U) & 0x0FU;
            LED_Write_Mask(binary_val, sys.brightness);
            break;
        }

        case MODE_ALTERNATE: {
            uint8_t group_a = sys.active_mask & 0x05U;
            uint8_t group_b = sys.active_mask & 0x0AU;
            if (group_a == 0 || group_b == 0) {
                LED_Write_Mask(toggle_phase ? sys.active_mask : 0x00, sys.brightness);
            } else {
                LED_Write_Mask(toggle_phase ? group_a : group_b, sys.brightness);
            }
            break;
        }

        case MODE_BREATHING:
        default:
            break;
    }

    if (sys.relay_mode == RELAY_MODE_SYNC_CLICK) {
        Relay_Set(toggle_phase);
    } else if (sys.relay_mode == RELAY_MODE_SPEED_AUTO) {
        Relay_Set(sys.step_period <= 600);
    }
}

static void Update_LED_Engine(void) {
    if (tim7_step_flag) {
        tim7_step_flag = 0;
        Advance_Pattern_Step();
    }

    if (sys.mode == MODE_BREATHING && !sys.paused) {
        uint32_t now = HAL_GetTick();
        uint32_t interval_ms = sys.step_period / 100U;
        if (interval_ms < 5U)  interval_ms = 5U;
        if (interval_ms > 50U) interval_ms = 50U;

        if ((now - last_breath_tick) >= interval_ms) {
            last_breath_tick = now;
            breath_val += (breath_dir * 25);
            if (breath_val >= (int16_t)sys.brightness) {
                breath_val = (int16_t)sys.brightness;
                breath_dir = -1;
            } else if (breath_val <= 10) {
                breath_val = 10;
                breath_dir = 1;
            }
            LED_Write_Mask(sys.active_mask, (uint16_t)breath_val);
        }
    }

    if (sys.relay_off_tick != 0 && (int32_t)(HAL_GetTick() - sys.relay_off_tick) >= 0) {
        sys.relay_off_tick = 0;
        Relay_Set(0);
    }
}

/* ==================== IR COMBO & COMMAND PARSER ==================== */

static void Execute_IR_Combo(uint32_t code) {
    switch (code) {
        case 0:
            sys.active_mask = 0x00;
            sys.fast_mask   = 0x00;
            LED_Write_Mask(0x00, 0);
            break;
        case 1:
        case 2:
        case 3:
        case 4: {
            uint8_t bit = (uint8_t)(1U << (code - 1U));
            sys.mode = MODE_MANUAL_BOOST;
            sys.active_mask ^= bit;
            sys.fast_mask   &= (uint8_t)(~bit);
            LED_Write_Mask(sys.active_mask, sys.brightness);
            break;
        }
        case 5: sys.mode = MODE_CHASER;    if (!sys.active_mask) sys.active_mask = 0x0F; break;
        case 6: sys.mode = MODE_PINGPONG;  if (!sys.active_mask) sys.active_mask = 0x0F; break;
        case 7: sys.mode = MODE_BINARY;    break;
        case 8: sys.mode = MODE_BREATHING; if (!sys.active_mask) sys.active_mask = 0x0F; break;
        case 9: sys.mode = MODE_ALTERNATE; if (!sys.active_mask) sys.active_mask = 0x0F; break;

        case 12:
            sys.mode         = MODE_MANUAL_BOOST;
            sys.active_mask |= (1U << 0) | (1U << 1);
            sys.fast_mask   |= (1U << 0) | (1U << 1);
            Set_TIM7_Period(sys.step_period / 2U);
            break;

        case 23:
            sys.mode         = MODE_MANUAL_BOOST;
            sys.active_mask |= (1U << 1) | (1U << 2);
            sys.fast_mask   |= (1U << 1) | (1U << 2);
            Set_TIM7_Period(sys.step_period / 2U);
            break;

        case 34:
            sys.mode         = MODE_MANUAL_BOOST;
            sys.active_mask |= (1U << 2) | (1U << 3);
            sys.fast_mask   |= (1U << 2) | (1U << 3);
            Set_TIM7_Period(sys.step_period / 2U);
            break;

        case 14:
            sys.mode        = MODE_ALTERNATE;
            sys.active_mask = (1U << 0) | (1U << 3);
            Set_TIM7_Period(500);
            break;

        case 123:
            sys.mode        = MODE_CHASER;
            sys.active_mask = 0x07;
            Set_TIM7_Period(500);
            break;

        case 1234:
            sys.mode        = MODE_PINGPONG;
            sys.active_mask = 0x0F;
            sys.relay_mode  = RELAY_MODE_SYNC_CLICK;
            Set_TIM7_Period(600);
            Set_TIM7_Paused(0);
            break;

        case 55:
            Set_TIM3_Prescaler(8999);
            break;

        case 66:
            Set_TIM3_Prescaler(89);
            break;

        case 77:
            sys.relay_mode = RELAY_MODE_MANUAL;
            Relay_Pulse_Ms(3000);
            break;

        case 88:
            sys.direction   ^= 1U;
            sys.active_mask  = (uint8_t)((~sys.active_mask) & 0x0FU);
            break;

        case 99:
            sys.relay_mode = RELAY_MODE_MANUAL;
            Relay_Toggle();
            break;

        default:
            break;
    }
}

static void Push_IR_Digit(uint8_t digit) {
    uint32_t now = HAL_GetTick();
    if (combo_digits > 0 && (now - combo_last_tick) < 700U) {
        if (combo_digits < 4U) {
            combo_buffer = (combo_buffer * 10U) + digit;
            combo_digits++;
        }
    } else {
        combo_buffer = digit;
        combo_digits = 1;
    }
    combo_last_tick = now;
}

static void Flush_IR_Combo(void) {
    if (combo_digits == 0) return;

    /* Two or more zeros ("00") triggers Master Kill */
    if (combo_buffer == 0 && combo_digits >= 2) {
        sys.active_mask = 0x00;
        sys.fast_mask   = 0x00;
        sys.relay_mode  = RELAY_MODE_MANUAL;
        Set_TIM7_Paused(1);
        LED_Write_Mask(0x00, 0);
        Relay_Set(0);
    } else {
        Execute_IR_Combo(combo_buffer);
    }

    combo_buffer = 0;
    combo_digits = 0;
}

static void Handle_IR_Command(uint8_t cmd, uint8_t is_repeat) {
    if (is_repeat) {
        if (cmd == IR_CMD_UP)   Speed_Faster();
        if (cmd == IR_CMD_DOWN) Speed_Slower();
        return;
    }

    switch (cmd) {
        case IR_CMD_0:     Push_IR_Digit(0); break;
        case IR_CMD_1:     Push_IR_Digit(1); break;
        case IR_CMD_2:     Push_IR_Digit(2); break;
        case IR_CMD_3:     Push_IR_Digit(3); break;
        case IR_CMD_4:     Push_IR_Digit(4); break;
        case IR_CMD_5:     Push_IR_Digit(5); break;
        case IR_CMD_6:     Push_IR_Digit(6); break;
        case IR_CMD_7:     Push_IR_Digit(7); break;
        case IR_CMD_8:     Push_IR_Digit(8); break;
        case IR_CMD_9:     Push_IR_Digit(9); break;

        case IR_CMD_UP:    Speed_Faster(); break;
        case IR_CMD_DOWN:  Speed_Slower(); break;
        case IR_CMD_LEFT:  sys.direction = 1; break;
        case IR_CMD_RIGHT: sys.direction = 0; break;

        case IR_CMD_OK:
            if (combo_digits > 0) Flush_IR_Combo();
            else                  Set_TIM7_Paused(!sys.paused);
            break;

        case IR_CMD_STAR:  Cycle_Brightness(); break;
        case IR_CMD_HASH:  Reset_Defaults();   break;
        default:           break;
    }
}

static void Poll_IR_Tasks(void) {
    if (ir_cmd_ready) {
        ir_cmd_ready = 0;
        UART_Print("IR CMD: 0x%02X (frame=0x%08lX)\r\n", ir_rx_cmd, (unsigned long)dbg_last_ir_frame);
        Handle_IR_Command(ir_rx_cmd, 0);
        dbg_edge_count = 0;
        dbg_max_dt = 0;
    }
    if (ir_repeat_ready) {
        ir_repeat_ready = 0;
        UART_Print("IR REPEAT: 0x%02X\r\n", ir_last_valid_cmd);
        Handle_IR_Command(ir_last_valid_cmd, 1);
        dbg_edge_count = 0;
        dbg_max_dt = 0;
    }
    /* If pulses arrived but did not form a valid NEC frame, report raw TIM2 timing */
    if (dbg_edge_count > 0 && (HAL_GetTick() - dbg_last_edge_tick) >= 150U) {
        UART_Print("IR RAW (not decoded): edges=%lu, max_dt=%lu us\r\n",
                   (unsigned long)dbg_edge_count, (unsigned long)dbg_max_dt);
        dbg_edge_count = 0;
        dbg_max_dt = 0;
    }
    if (combo_digits > 0 && (HAL_GetTick() - combo_last_tick) >= 700U) {
        Flush_IR_Combo();
    }
}

/* ==================== 4x4 MATRIX KEYPAD (S1-S16) ==================== */

static uint8_t Keypad_Scan_Raw(void) {
    uint8_t detected = 0;
    for (uint8_t r = 0; r < 4; r++) {
        HAL_GPIO_WritePin(ROW_PORTS[r], ROW_PINS[r], GPIO_PIN_RESET);
        for (volatile uint16_t d = 0; d < 60; d++) { __NOP(); }

        for (uint8_t c = 0; c < 4; c++) {
            if (HAL_GPIO_ReadPin(COL_PORTS[c], COL_PINS[c]) == GPIO_PIN_RESET) {
                detected = KEYMAP[r][c];
                break;
            }
        }
        HAL_GPIO_WritePin(ROW_PORTS[r], ROW_PINS[r], GPIO_PIN_SET);
        if (detected != 0) break;
    }
    return detected;
}

static void Handle_Keypad_Key(uint8_t key) {
    if (key == 16) {
        sys.keypad_page ^= 1U;
        LED_Blink_Ack(sys.keypad_page ? 2 : 1);
        return;
    }

    if (sys.keypad_page == 0) {
        switch (key) {
            case 1:  sys.active_mask ^= (1U << 0); LED_Write_Mask(sys.active_mask, sys.brightness); break;
            case 2:  sys.active_mask ^= (1U << 1); LED_Write_Mask(sys.active_mask, sys.brightness); break;
            case 3:  sys.active_mask ^= (1U << 2); LED_Write_Mask(sys.active_mask, sys.brightness); break;
            case 4:  sys.active_mask ^= (1U << 3); LED_Write_Mask(sys.active_mask, sys.brightness); break;
            case 5:  Speed_Faster(); break;
            case 6:  Speed_Slower(); break;
            case 7:  sys.mode = (LedMode_t)((sys.mode + 1U) % MODE_COUNT); break;
            case 8:  sys.direction ^= 1U; break;
            case 9:  Cycle_Brightness(); break;
            case 10:
                if      (sys.tim3_psc == 89)   Set_TIM3_Prescaler(8999);
                else if (sys.tim3_psc == 8999) Set_TIM3_Prescaler(22499);
                else                           Set_TIM3_Prescaler(89);
                break;
            case 11: sys.relay_mode = RELAY_MODE_MANUAL; Relay_Toggle(); break;
            case 12:
                sys.relay_mode = (RelayMode_t)((sys.relay_mode + 1U) % 3U);
                if (sys.relay_mode == RELAY_MODE_MANUAL) Relay_Set(0);
                break;
            case 13:
                sys.active_mask = 0x00;
                sys.fast_mask   = 0x00;
                sys.relay_mode  = RELAY_MODE_MANUAL;
                Set_TIM7_Paused(1);
                LED_Write_Mask(0x00, 0);
                Relay_Set(0);
                break;
            case 14: Set_TIM7_Paused(!sys.paused); break;
            case 15: Reset_Defaults(); break;
            default: break;
        }
    } else {
        switch (key) {
            case 1:  Set_TIM7_Period(499);   break;
            case 2:  Set_TIM7_Period(1999);  break;
            case 3:  Set_TIM7_Period(4999);  break;
            case 4:  Set_TIM7_Period(9999);  break;
            case 5:  Set_TIM3_Prescaler(89);    break;
            case 6:  Set_TIM3_Prescaler(899);   break;
            case 7:  Set_TIM3_Prescaler(8999);  break;
            case 8:  Set_TIM3_Prescaler(22499); break;
            case 9:  sys.brightness = 50;  break;
            case 10: sys.brightness = 250; break;
            case 11: sys.brightness = 500; break;
            case 12: sys.brightness = 999; break;
            case 13: Set_TIM7_Paused(1); Advance_Pattern_Step(); break;
            case 14: sys.relay_mode = RELAY_MODE_MANUAL; Relay_Pulse_Ms(3000); break;
            case 15: Set_TIM7_Prescaler(8999); Set_TIM3_Prescaler(89); break;
            default: break;
        }
    }
}

static void Poll_Keypad(void) {
    uint32_t now = HAL_GetTick();
    if ((now - last_scan_tick) < 25U) return;
    last_scan_tick = now;

    uint8_t current = Keypad_Scan_Raw();
    if (current != 0 && last_key_state == 0) {
        Handle_Keypad_Key(current);
    }
    last_key_state = current;
}

/* ==================== INTERRUPT CALLBACKS ==================== */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin != GPIO_PIN_0) return;

    uint32_t now = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t dt  = now - ir_last_edge_us;
    ir_last_edge_us = now;

    dbg_edge_count++;
    dbg_last_edge_tick = HAL_GetTick();
    if (dt < 50000U && dt > dbg_max_dt) {
        dbg_max_dt = dt;
    }

    if (dt >= 12500U && dt <= 14800U) {
        ir_receiving = 1;
        ir_bit_index = 0;
        ir_shift_reg = 0;
        return;
    }

    if (dt >= 10500U && dt < 12500U) {
        ir_repeat_ready = 1;
        return;
    }

    if (ir_receiving) {
        if (dt >= 1800U && dt <= 2700U) {
            ir_shift_reg |= (1UL << ir_bit_index);
        } else if (dt < 900U || dt > 1450U) {
            ir_receiving = 0;
            return;
        }

        ir_bit_index++;
        if (ir_bit_index >= 32U) {
            ir_receiving = 0;
            uint8_t cmd     = (uint8_t)((ir_shift_reg >> 16) & 0xFFU);
            uint8_t inv_cmd = (uint8_t)((ir_shift_reg >> 24) & 0xFFU);

            if ((uint8_t)(cmd ^ inv_cmd) == 0xFFU) {
                dbg_last_ir_frame = ir_shift_reg;
                dbg_last_ir_cmd   = cmd;
                ir_rx_cmd         = cmd;
                ir_last_valid_cmd = cmd;
                ir_cmd_ready      = 1;
            }
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM7) {
        tim7_step_flag = 1;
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
    MX_TIM3_Init();
    MX_TIM7_Init();
    /* USER CODE BEGIN 2 */
    Relay_Set(0); // Start with relay OFF

    /* Start TIM2 (1 us free-running stopwatch for IR decoding) */
    HAL_TIM_Base_Start(&htim2);

    /* Start all 4 TIM3 PWM channels for the LEDs */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);





    /* Start TIM7 periodic interrupt for LED chaser timing */
    HAL_TIM_Base_Start_IT(&htim7);
    /* USER CODE END 2 */

    /* Initialize leds */
    BSP_LED_Init(LED2);

    /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);



    UART_Print("\r\n--- STM32F446RE Ready ---\r\n");



    /* USER CODE BEGIN BSP */

    /* -- Sample board code to switch on leds ---- */
    BSP_LED_On(LED2);

    /* USER CODE END BSP */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {

        Poll_IR_Tasks();
        Poll_Keypad();
        Update_LED_Engine();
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
    htim2.Init.Prescaler = 89;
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
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void)
{

    /* USER CODE BEGIN TIM3_Init 0 */

    /* USER CODE END TIM3_Init 0 */

    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    /* USER CODE BEGIN TIM3_Init 1 */

    /* USER CODE END TIM3_Init 1 */
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 89;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
    {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }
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
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN TIM3_Init 2 */

    /* USER CODE END TIM3_Init 2 */
    HAL_TIM_MspPostInit(&htim3);

}

/**
 * @brief TIM7 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM7_Init(void)
{

    /* USER CODE BEGIN TIM7_Init 0 */

    /* USER CODE END TIM7_Init 0 */

    TIM_MasterConfigTypeDef sMasterConfig = {0};

    /* USER CODE BEGIN TIM7_Init 1 */

    /* USER CODE END TIM7_Init 1 */
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = 8999;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = 65535;
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
    {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN TIM7_Init 2 */

    /* USER CODE END TIM7_Init 2 */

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
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_SET);

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_4, GPIO_PIN_SET);

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

    /*Configure GPIO pins : PC0 PC1 */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /*Configure GPIO pin : PA0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pins : PA1 PA4 */
    GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pins : USART_TX_Pin USART_RX_Pin */
    GPIO_InitStruct.Pin = USART_TX_Pin|USART_RX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pin : PC7 */
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /*Configure GPIO pin : PA8 */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pins : PB6 PB8 PB9 */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* EXTI interrupt init*/
    HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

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
     *     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
