/*
 * Orion Musico - mini piano firmware
 * MCU:   STM32F103RET6 (70 MHz core from 25 MHz HSE, STM32 HAL)
 * Keys:  8 MX1A-11NW switches in a 2x4 matrix with IN4148 diodes
 * Audio: PAM8302AASCR class-D amp, GSPK2307P-8R1W 8 ohm speaker
 *
 * PIN ASSUMPTIONS (read from the EasyEDA schematic labels):
 *   COL1..COL4 = PB5, PB4, PB3, PD2   (labelled on the MCU pins)
 *   ROW0, ROW1 = PB7, PB6             (labelled on the MCU pins)
 *   AUDIOTOGPIO = PB8                 (labelled; assumed to be the amp SD/enable line)
 *   Audio PWM  = PA0 (TIM2_CH1)       (NOT labelled in the schematic: please verify)
 *
 * Scan method: the diodes point COL -> ROW, so each column is driven high
 * in turn and the rows are read with pull-downs. If keys read wrong, the
 * diode direction may be the other way round; swap the drive/read roles.
 */

#include "stm32f1xx_hal.h"

/* ---------- Pin map ---------- */
#define COL_PORT_B    GPIOB
#define COL_PORT_D    GPIOD
#define COL_NUM       4
#define ROW_NUM       2

#define AUDIO_EN_PORT GPIOB
#define AUDIO_EN_PIN  GPIO_PIN_8

/* ---------- Note table (8 keys) ----------
 * Key index = row * 4 + col
 * Row0: C4 D4 E4 F4   Row1: G4 A4 B4 C5
 */
static const uint16_t note_freq[8] = {
    262, 294, 330, 349,   /* C4 D4 E4 F4 */
    392, 440, 494, 523    /* G4 A4 B4 C5 */
};

static TIM_HandleTypeDef htim2;
static volatile uint8_t current_key = 0xFF;

/* ---------- Helpers ---------- */
static void SystemClock_Config(void);
static void GPIO_Init(void);
static void Audio_Init(void);
static void Audio_Play(uint16_t freq_hz);
static void Audio_Stop(void);
static int8_t Keys_Scan(void);

static inline void Col_Set(uint8_t col, GPIO_PinState s)
{
    switch (col) {
    case 0: HAL_GPIO_WritePin(COL_PORT_B, GPIO_PIN_5, s); break;
    case 1: HAL_GPIO_WritePin(COL_PORT_B, GPIO_PIN_4, s); break;
    case 2: HAL_GPIO_WritePin(COL_PORT_B, GPIO_PIN_3, s); break;
    case 3: HAL_GPIO_WritePin(COL_PORT_D, GPIO_PIN_2, s); break;
    }
}

static inline GPIO_PinState Row_Read(uint8_t row)
{
    if (row == 0) return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
}

/* ---------- Main ---------- */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_Init();
    Audio_Init();

    while (1) {
        int8_t key = Keys_Scan();

        if (key >= 0 && key != current_key) {
            current_key = (uint8_t)key;
            Audio_Play(note_freq[key]);
        } else if (key < 0 && current_key != 0xFF) {
            current_key = 0xFF;
            Audio_Stop();
        }

        HAL_Delay(5);   /* ~5 ms scan period doubles as crude debounce */
    }
}

/* ---------- Key scanning ---------- */
static int8_t Keys_Scan(void)
{
    for (uint8_t c = 0; c < COL_NUM; c++) {
        /* Drive only this column high, others low */
        for (uint8_t k = 0; k < COL_NUM; k++)
            Col_Set(k, (k == c) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        HAL_Delay(0);   /* settle; increase if crosstalk is seen */

        for (uint8_t r = 0; r < ROW_NUM; r++) {
            if (Row_Read(r) == GPIO_PIN_SET)
                return (int8_t)(r * COL_NUM + c);
        }
    }
    /* Leave all columns low when idle */
    for (uint8_t k = 0; k < COL_NUM; k++) Col_Set(k, GPIO_PIN_RESET);
    return -1;
}

/* ---------- GPIO ---------- */
static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* Column outputs, push-pull, low when idle */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = GPIO_PIN_5 | GPIO_PIN_4 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, g.Pin, GPIO_PIN_RESET);

    g.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &g);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);

    /* Row inputs with pull-down */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    g.Pin  = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &g);

    /* Amp enable (AUDIOTOGPIO), active high assumed */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Pin   = AUDIO_EN_PIN;
    HAL_GPIO_Init(AUDIO_EN_PORT, &g);
    HAL_GPIO_WritePin(AUDIO_EN_PORT, AUDIO_EN_PIN, GPIO_PIN_RESET);
}

/* ---------- Audio: TIM2 CH1 on PA0 generates the square wave ---------- */
static void Audio_Init(void)
{
    GPIO_InitTypeDef g = {0};
    TIM_OC_InitTypeDef oc = {0};

    g.Pin   = GPIO_PIN_0;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    __HAL_RCC_TIM2_CLK_ENABLE();

    /* 1 MHz timer tick: TIM2 clock = 70 MHz, so PSC = 70 - 1 = 69 */
    htim2.Instance           = TIM2;
    htim2.Init.Prescaler     = 69;
    htim2.Init.CounterMode   = TIM_COUNTERMODE_UP;
    htim2.Init.Period        = 1000;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_PWM_Init(&htim2);

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 500;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_1);
}

static void Audio_Play(uint16_t freq_hz)
{
    uint32_t period = 1000000UL / freq_hz;   /* in 1 us ticks */
    __HAL_TIM_SET_AUTORELOAD(&htim2, period - 1);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (period - 1) / 2);

    HAL_GPIO_WritePin(AUDIO_EN_PORT, AUDIO_EN_PIN, GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
}

static void Audio_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    HAL_GPIO_WritePin(AUDIO_EN_PORT, AUDIO_EN_PIN, GPIO_PIN_RESET);
}

/* ---------- Clock: 25 MHz HSE (X1) -> PREDIV /5 -> PLL x14 = 70 MHz ----------
 * 25 MHz cannot reach exactly 72 MHz with integer PLL settings, so the
 * core runs at 70 MHz. APB1 /2 gives TIM2 a 70 MHz clock, hence PSC = 69
 * for the 1 MHz tick used in Audio_Init(). */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState            = RCC_HSE_ON;
    osc.HSEPredivValue      = RCC_HSE_PREDIV_DIV5;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL          = RCC_PLL_MUL14;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);
}
