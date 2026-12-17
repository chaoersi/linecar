#include "line_sensor.h"
#include "main.h"
#include <stdbool.h>

#define LF_ADDR 0x12U
#define LF_REG  0x30U
#define POLL_MS 20U

typedef struct {
    GPIO_TypeDef *port;
    uint16_t scl, sda;
    bool white_low, left_bit7;  // Verify both flags separately on each module.
} Bus;

static const Bus buses[] = {
    {GPIOC, GPIO_PIN_0,  GPIO_PIN_1,  true, true},
    {GPIOC, GPIO_PIN_2,  GPIO_PIN_3,  true, true},
    {GPIOB, GPIO_PIN_10, GPIO_PIN_11, true, true}
};

volatile LfSample lf[3];

// The current Cube project uses a 1 ms SysTick driven by HCLK.
static void delay_half(void)
{
    uint32_t period = SysTick->LOAD + 1U;
    uint32_t ticks = (period + 99U) / 100U;  // about 10 us
    uint32_t start = SysTick->VAL;
    for (;;) {
        uint32_t now = SysTick->VAL;
        uint32_t elapsed = start >= now ? start - now : start + period - now;
        if (elapsed >= ticks) return;
    }
}

static void drive(const Bus *b, uint16_t pin, bool release)
{
    HAL_GPIO_WritePin(b->port, pin, release ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_half();
}

static bool high(const Bus *b, uint16_t pin)
{
    return HAL_GPIO_ReadPin(b->port, pin) == GPIO_PIN_SET;
}

static bool clock_high(const Bus *b)
{
    drive(b, b->scl, true);
    for (unsigned n = 0; n < 50; ++n) {
        if (high(b, b->scl)) return true;
        delay_half();
    }
    return false;
}

// Also used for the repeated START after selecting the register.
static LfStatus start(const Bus *b)
{
    drive(b, b->sda, true);
    if (!clock_high(b)) return LF_CLOCK_TIMEOUT;
    if (!high(b, b->sda)) return LF_BUS_LOW;
    drive(b, b->sda, false);
    drive(b, b->scl, false);
    return LF_OK;
}

static LfStatus send_byte(const Bus *b, uint8_t value, LfStatus nack)
{
    for (unsigned bit = 0x80; bit; bit >>= 1) {
        drive(b, b->sda, (value & bit) != 0);
        if (!clock_high(b)) return LF_CLOCK_TIMEOUT;
        drive(b, b->scl, false);
    }
    drive(b, b->sda, true);
    if (!clock_high(b)) return LF_CLOCK_TIMEOUT;
    bool missing = high(b, b->sda);
    drive(b, b->scl, false);
    return missing ? nack : LF_OK;
}

static LfStatus receive_byte(const Bus *b, uint8_t *raw)
{
    uint8_t value = 0;
    drive(b, b->sda, true);
    for (unsigned i = 0; i < 8; ++i) {
        if (!clock_high(b)) return LF_CLOCK_TIMEOUT;
        value = (value << 1) | high(b, b->sda);
        drive(b, b->scl, false);
    }
    // SDA stays released for the master's final NACK.
    if (!clock_high(b)) return LF_CLOCK_TIMEOUT;
    drive(b, b->scl, false);
    *raw = value;
    return LF_OK;
}

static LfStatus read_sensor(const Bus *b, uint8_t *raw)
{
    LfStatus s = start(b);
    if (s != LF_OK) return s;
    s = send_byte(b, LF_ADDR << 1, LF_NO_ADDRESS_ACK);
    if (s == LF_OK) s = send_byte(b, LF_REG, LF_NO_REGISTER_ACK);
    if (s == LF_OK) s = start(b);
    if (s == LF_OK) s = send_byte(b, (LF_ADDR << 1) | 1U, LF_NO_READ_ACK);
    if (s == LF_OK) s = receive_byte(b, raw);

    // Issue STOP and release both pins, including on error.
    drive(b, b->scl, false);
    drive(b, b->sda, false);
    if (!clock_high(b)) s = LF_CLOCK_TIMEOUT;
    drive(b, b->sda, true);
    if (s == LF_OK && !high(b, b->sda)) return LF_BUS_LOW;
    return s;
}

void line_sensor_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef pins = {
        .Mode = GPIO_MODE_OUTPUT_OD,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW
    };
    for (unsigned i = 0; i < 3; ++i) {
        const Bus *b = &buses[i];
        pins.Pin = b->scl | b->sda;
        HAL_GPIO_WritePin(b->port, pins.Pin, GPIO_PIN_SET);
        HAL_GPIO_Init(b->port, &pins);
    }
}

void line_sensor_poll(uint32_t now_ms)
{
    static uint32_t last_ms;
    if (now_ms - last_ms < POLL_MS) return;
    last_ms = now_ms;

    for (unsigned i = 0; i < 3; ++i) {
        const Bus *b = &buses[i];
        volatile LfSample *out = &lf[i];
        uint8_t raw = 0;
        LfStatus status = read_sensor(b, &raw);
        if (status == LF_OK) {
            out->raw = raw;
            out->line = line_decode(raw, b->white_low, b->left_bit7);
            out->last_good_ms = HAL_GetTick();
            out->good++;
        } else {
            out->raw = 0;
            out->line = (Line){.state = LINE_INVALID};
            out->errors++;
        }
        out->status = status;
    }
}
