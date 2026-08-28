/*
 * ============================================================
 * PROJECT : SmartNav - Smart Navigation for Visually Impaired
 * BOARD   : STM32 NUCLEO-F401RE
 * VERSION : FINAL V14 - Bluetooth HC-05 added
 * ============================================================
 * PIN MAPPING (VERIFIED AND WORKING):
 *   PA0  (A0)  = IR Sensor        ADC1_IN0
 *   PA2        = USART2_TX        PuTTY 115200
 *   PA3        = USART2_RX        PuTTY 115200
 *   PA5  (D13) = TIM2_CH1         Motor PWM
 *   PA6  (D12) = ECHO Down        Input Pull-down
 *   PA7  (D11) = ECHO Front       Input Pull-down
 *   PA8  (D7)  = ECHO Left        Input Pull-down
 *   PA9  (D8)  = USART1_TX        DFPlayer RX via 1k
 *   PA10 (D2)  = TRIG Front       Output
 *   PB4  (D5)  = TRIG Down        Output
 *   PB5  (D4)  = TRIG Left        Output
 *   PB12       = SOS External     Input Pull-up
 *   PC13       = SOS Onboard      Input No-pull
 *   PC6        = USART6_TX        HC-05 RXD via voltage divider
 *   PC7        = USART6_RX        HC-05 TXD direct
 *
 * SD CARD STRUCTURE:
 *   01/001.mp3 = Warning obstacle detected
 *   02/001.mp3 = Stop obstacle very close
 *   03/001.mp3 = Pothole detected
 *   04/001.mp3 = SOS emergency alert
 *
 * ALGORITHMS:
 *   1. Median Filter     - 5 samples
 *   2. Weighted Hazard   - F:60% L:30% D:10%
 *   3. Fuzzy Logic Motor - smooth vibration
 *   4. FSM               - SAFE/WARNING/CRITICAL/SOS
 * ============================================================
 */

#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

ADC_HandleTypeDef  hadc1;
TIM_HandleTypeDef  htim2;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

uint32_t ir_val = 0;
uint32_t f_dist = 0;
uint32_t l_dist = 0;
uint32_t d_dist = 0;

#define STATE_SAFE     0
#define STATE_WARNING  1
#define STATE_CRITICAL 2
#define STATE_SOS      3

#define DIST_CRITICAL   20
#define DIST_WARNING   100
#define DIST_MAX       400
#define IR_POTHOLE     300

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);

/* ============================================================
 * DWT microsecond delay
 * ============================================================ */
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (HAL_RCC_GetHCLKFreq() / 1000000);
    while ((DWT->CYCCNT - start) < ticks);
}

/* ============================================================
 * UART print to PuTTY
 * ============================================================ */
void uart_print(char *msg) {
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 200);
}

/* ============================================================
 * Bluetooth send to phone
 * ============================================================ */
void bt_send(char *msg) {
    HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 200);
}

/* ============================================================
 * DFPlayer Mini - folder based
 * ============================================================ */
void df_send(uint8_t cmd, uint8_t p1, uint8_t p2) {
    uint8_t buf[8] = {0x7E, 0xFF, 0x06, cmd, 0x00, p1, p2, 0xEF};
    HAL_UART_Transmit(&huart1, buf, 8, 500);
    HAL_Delay(500);
}

void df_init(void) {
    HAL_Delay(1500);
    df_send(0x0C, 0x00, 0x00);
    HAL_Delay(2000);
    df_send(0x09, 0x00, 0x02);
    HAL_Delay(500);
    df_send(0x06, 0x00, 28);
    HAL_Delay(500);
}

void df_play(uint8_t folder) {
    df_send(0x0F, folder, 0x01);
}

/* ============================================================
 * IR sensor
 * ============================================================ */
uint32_t read_ir(void) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint32_t val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

/* ============================================================
 * Motor PWM
 * ============================================================ */
void set_motor(uint8_t percent) {
    if (percent > 100) percent = 100;
    uint32_t pulse = (percent == 100) ? 999 : (uint32_t)(percent * 10);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

/* ============================================================
 * ALGORITHM 1a - Single ultrasonic reading
 * ============================================================ */
uint32_t get_dist(GPIO_TypeDef* TP, uint16_t TPin,
                  GPIO_TypeDef* EP, uint16_t EPin) {
    uint32_t t_start, t_end, timeout;
    HAL_GPIO_WritePin(TP, TPin, GPIO_PIN_RESET);
    delay_us(4);
    HAL_GPIO_WritePin(TP, TPin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(TP, TPin, GPIO_PIN_RESET);

    timeout = 25000;
    while (HAL_GPIO_ReadPin(EP, EPin) == GPIO_PIN_RESET) {
        delay_us(1);
        if (--timeout == 0) return DIST_MAX;
    }
    t_start = DWT->CYCCNT;
    timeout = 25000;
    while (HAL_GPIO_ReadPin(EP, EPin) == GPIO_PIN_SET) {
        delay_us(1);
        if (--timeout == 0) return DIST_MAX;
    }
    t_end = DWT->CYCCNT;

    uint32_t duration_us = (t_end - t_start) / 84;
    uint32_t dist_cm     = (duration_us * 34) / 2000;
    if (dist_cm == 0 || dist_cm > DIST_MAX) return DIST_MAX;
    return dist_cm;
}

/* ============================================================
 * ALGORITHM 1b - Median filter 5 samples
 * ============================================================ */
uint32_t median_dist(GPIO_TypeDef* TP, uint16_t TPin,
                     GPIO_TypeDef* EP, uint16_t EPin) {
    uint32_t r[5];
    int i, j;
    for (i = 0; i < 5; i++) {
        r[i] = get_dist(TP, TPin, EP, EPin);
        HAL_Delay(20);
    }
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4 - i; j++)
            if (r[j] > r[j+1]) {
                uint32_t tmp = r[j];
                r[j]   = r[j+1];
                r[j+1] = tmp;
            }
    return r[2];
}

/* ============================================================
 * ALGORITHM 2 - Weighted Hazard Score
 * ============================================================ */
uint32_t hazard_score(uint32_t f, uint32_t l, uint32_t d) {
    uint32_t sf = (DIST_MAX > f) ? (DIST_MAX - f) : 0;
    uint32_t sl = (DIST_MAX > l) ? (DIST_MAX - l) : 0;
    uint32_t sd = (DIST_MAX > d) ? (DIST_MAX - d) : 0;
    return (6*sf + 3*sl + 1*sd);
}

/* ============================================================
 * ALGORITHM 3 - Fuzzy Logic Motor
 * ============================================================ */
uint8_t fuzzy_motor(uint32_t dist) {
    if (dist >= 100) return 0;
    if (dist <= 2)   return 100;
    if (dist < 20) {
        uint32_t span = 20 - dist;
        uint8_t  pct  = (uint8_t)(60 + (span * 40) / 18);
        return (pct > 100) ? 100 : pct;
    } else {
        uint32_t span = 100 - dist;
        return (uint8_t)(10 + (span * 50) / 80);
    }
}

/* ============================================================
 * MAIN
 * ============================================================ */
int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_USART1_UART_Init();
    MX_USART6_UART_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    DWT_Init();

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    set_motor(0);
    df_init();

    uart_print("=================================================\r\n");
    uart_print(" SmartNav FINAL V14 - Bluetooth Ready\r\n");
    uart_print(" Median + WeightedScore + FuzzyLogic + FSM\r\n");
    uart_print("=================================================\r\n");

    bt_send("SmartNav Ready - Bluetooth Connected!\r\n");

    uint8_t  current_state   = STATE_SAFE;
    uint8_t  last_state      = 255;
    uint32_t sos_time        = 0;
    uint32_t ext_btn_time    = 0;
    uint32_t last_voice_time = 0;

    while (1) {
        char msg[180];

        /* ALGORITHM 1 - Median filtered sensor readings */
        f_dist = median_dist(GPIOA, GPIO_PIN_10, GPIOA, GPIO_PIN_7);
        HAL_Delay(30);
        l_dist = median_dist(GPIOB, GPIO_PIN_5,  GPIOA, GPIO_PIN_8);
        HAL_Delay(30);
        d_dist = median_dist(GPIOB, GPIO_PIN_4,  GPIOA, GPIO_PIN_6);
        HAL_Delay(30);
        ir_val = read_ir();

        /* ALGORITHM 2 - Weighted hazard score */
        uint32_t score = hazard_score(f_dist, l_dist, d_dist);

        /* Closest obstacle */
        uint32_t closest = f_dist;
        if (l_dist < closest) closest = l_dist;
        if (d_dist < closest) closest = d_dist;

        /* ALGORITHM 3 - Fuzzy motor */
        uint8_t mtr     = fuzzy_motor(closest);
        uint8_t pothole = (ir_val < IR_POTHOLE) ? 1 : 0;

        /* SOS buttons */
        uint8_t  sos = 0;
        uint32_t now = HAL_GetTick();

        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) {
            if (now - sos_time > 2000) {
                sos      = 1;
                sos_time = now;
            }
        }
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) {
            if (now - ext_btn_time > 2000) {
                sos          = 1;
                ext_btn_time = now;
            }
        }

        /* ALGORITHM 4 - FSM */
        if (sos) {
            current_state = STATE_SOS;
        } else if (closest < DIST_CRITICAL) {
            current_state = STATE_CRITICAL;
        } else if (closest < DIST_WARNING) {
            current_state = STATE_WARNING;
        } else if (pothole) {
            current_state = STATE_CRITICAL;
        } else {
            current_state = STATE_SAFE;
        }

        /* FSM Actions - voice + bluetooth on state change or every 6s */
        switch (current_state) {

            case STATE_SAFE:
                set_motor(0);
                if (last_state != STATE_SAFE) {
                    uart_print(">> SAFE - Path is clear\r\n");
                    bt_send("✅ SAFE: Path is clear\r\n");
                }
                break;

            case STATE_WARNING:
                set_motor(mtr);
                if (last_state != STATE_WARNING ||
                    now - last_voice_time > 6000) {
                    uart_print(">> WARNING - Obstacle nearby!\r\n");
                    bt_send("⚠ WARNING: Obstacle nearby!\r\n");
                    df_play(1);
                    last_voice_time = now;
                }
                break;

            case STATE_CRITICAL:
                set_motor(100);
                if (last_state != STATE_CRITICAL ||
                    now - last_voice_time > 6000) {
                    if (pothole && closest >= DIST_CRITICAL) {
                        uart_print(">> CRITICAL - Pothole detected!\r\n");
                        bt_send("⚠ CRITICAL: Pothole detected! Step carefully!\r\n");
                        df_play(3);
                    } else {
                        uart_print(">> CRITICAL - Stop! Very close!\r\n");
                        bt_send("🛑 CRITICAL: Stop! Obstacle very close!\r\n");
                        df_play(2);
                    }
                    last_voice_time = now;
                }
                break;

            case STATE_SOS:
                set_motor(100);
                uart_print(">> !!!!! SOS EMERGENCY ALERT !!!!!\r\n");
                bt_send("🆘 SOS: EMERGENCY ALERT! User needs help!\r\n");
                df_play(4);
                last_voice_time = now;
                HAL_Delay(4000);
                set_motor(0);
                current_state = STATE_SAFE;
                last_state    = STATE_SOS;
                break;
        }

        last_state = current_state;

        const char* ss =
            (current_state == STATE_SAFE)     ? "SAFE    " :
            (current_state == STATE_WARNING)  ? "WARNING " :
            (current_state == STATE_CRITICAL) ? "CRITICAL" : "SOS     ";

        sprintf(msg,
            "[%s] F:%3lucm L:%3lucm D:%3lucm IR:%4lu Sc:%lu M:%u%%\r\n",
            ss, f_dist, l_dist, d_dist, ir_val, score, mtr);
        uart_print(msg);

        HAL_Delay(50);
    }
}

static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin  = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin       = GPIO_PIN_5;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_10;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 16;
    RCC_OscInitStruct.PLL.PLLN            = 336;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ            = 7;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}

static void MX_ADC1_Init(void) {
    ADC_ChannelConfTypeDef sConfig = {0};
    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    HAL_ADC_Init(&hadc1);
    sConfig.Channel      = ADC_CHANNEL_0;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}

static void MX_TIM2_Init(void) {
    TIM_OC_InitTypeDef sConfigOC = {0};
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 83;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 999;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim2);
    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1);
}

static void MX_USART1_UART_Init(void) {
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 9600;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static void MX_USART2_UART_Init(void) {
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}

static void MX_USART6_UART_Init(void) {
    huart6.Instance          = USART6;
    huart6.Init.BaudRate     = 9600;
    huart6.Init.WordLength   = UART_WORDLENGTH_8B;
    huart6.Init.StopBits     = UART_STOPBITS_1;
    huart6.Init.Parity       = UART_PARITY_NONE;
    huart6.Init.Mode         = UART_MODE_TX_RX;
    huart6.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart6.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart6);
}

void Error_Handler(void) { __disable_irq(); while (1); }
