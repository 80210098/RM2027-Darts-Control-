#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "main.h"
#include "hx711.h"

static uint32_t tick, mask, word, clocks;
static int sck, ready, stuck_low, gpio_init_count;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1; }
void __set_PRIMASK(uint32_t value) { mask = value; }
void HAL_GPIO_Init(void *port, GPIO_InitTypeDef *gpio)
{
    assert(port == GPIOB);
    if (gpio->Pin == GPIO_PIN_13) {
        assert(gpio->Mode == GPIO_MODE_OUTPUT_PP);
        assert(sck == 0);
    } else {
        assert(gpio->Pin == GPIO_PIN_14);
        assert(gpio->Mode == GPIO_MODE_INPUT && gpio->Pull == GPIO_PULLUP);
    }
    gpio_init_count++;
}
void HAL_GPIO_WritePin(void *port, uint32_t pin, GPIO_PinState state)
{
    assert(port == GPIOB && pin == GPIO_PIN_13);
    if (state && !sck && ready) {
        assert(mask == 1);
        clocks++;
    }
    sck = state;
}
GPIO_PinState HAL_GPIO_ReadPin(void *port, uint32_t pin)
{
    assert(port == GPIOB && pin == GPIO_PIN_14);
    if (stuck_low) return GPIO_PIN_RESET;
    if (!ready) return GPIO_PIN_SET;
    if (sck && clocks >= 1 && clocks <= 24)
        return (word >> (24 - clocks)) & 1u;
    return clocks >= 25 ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void DWT_Delay(float seconds)
{
    assert(seconds >= 0.000001f);
    if (sck && seconds < 0.000060f)
        assert(mask == 1); // ISR cannot stretch an active read pulse
}
static void Init(void)
{
    ready = stuck_low = sck = gpio_init_count = 0;
    mask = clocks = tick = 0;
    HX711Init();
    assert(gpio_init_count == 2 && sck == 0);
    assert(hx711.status == HX711_WAITING && !hx711.force_valid);
}
static void Feed(int32_t raw)
{
    tick += 100;
    clocks = 0;
    ready = 1;
    word = (uint32_t)raw & 0xffffffu;
    uint32_t saved_mask = mask;
    HX711Poll();
    assert(clocks == 25 && sck == 0 && mask == saved_mask);
    ready = 0;
}
int main(void)
{
    Init();
    HX711Poll();
    assert(clocks == 0 && hx711.sample_count == 0);
    tick = 999;
    HX711Poll();
    assert(hx711.status == HX711_WAITING);
    tick = 1000;
    HX711Poll();
    assert(hx711.status == HX711_TIMEOUT && !hx711.online);
    Feed(0x123456);
    assert(hx711.raw == 0x123456 && hx711.online && hx711.data_valid);
    Feed(-1);
    assert(hx711.raw == -1);
    mask = 1;
    Feed(-8388607);
    assert(hx711.raw == -8388607 && mask == 1);
    mask = 0;
    Feed(8388607);
    assert(hx711.status == HX711_SATURATED && !hx711.data_valid);
    Feed(-8388608);
    assert(hx711.raw == -8388608 && hx711.status == HX711_SATURATED);
    Feed(0);
    assert(hx711.filtered_raw == 0 && hx711.status == HX711_OK);

    Init();
    for (int i = 1; i <= 20; ++i) Feed(i);
    assert(hx711.filtered_raw == 12.5f); // last 16 values: 5..20
    hx711.tare_request = 1;
    for (int i = 0; i < 15; ++i) Feed(1000);
    assert(hx711.tare_busy && !hx711.zero_valid && !hx711.force_valid);
    Feed(1000);
    assert(!hx711.tare_busy && hx711.zero_valid && hx711.zero_offset == 1000);
    assert(isnan(hx711.force_N)); // no invented calibration
    hx711.counts_per_N = -100.0f;
    for (int i = 0; i < 16; ++i) Feed(0);
    assert(hx711.force_valid && hx711.net_counts == -1000.0f);
    assert(fabsf(hx711.force_N - 10.0f) < 0.00001f);
    assert(fabsf(hx711.mass_kg - 10.0f / 9.80665f) < 0.00001f);
    hx711.counts_per_N = NAN;
    HX711Poll();
    assert(!hx711.force_valid && isnan(hx711.force_N));
    hx711.counts_per_N = INFINITY;
    HX711Poll();
    assert(!hx711.force_valid);
    hx711.counts_per_N = 0;
    HX711Poll();
    assert(!hx711.force_valid);
    hx711.counts_per_N = 100;
    tick += 1000;
    HX711Poll();
    assert(!hx711.online && !hx711.data_valid && !hx711.force_valid);
    Feed(1200);
    assert(hx711.filtered_raw == 1200 && hx711.force_N == 2.0f);

    stuck_low = 1;
    uint32_t count = hx711.sample_count;
    Feed(0);
    assert(hx711.status == HX711_FRAME_ERROR && hx711.frame_errors == 1);
    assert(!hx711.data_valid && hx711.sample_count == count);
    stuck_low = 0;
    Feed(1400);
    assert(hx711.filtered_raw == 1400 && hx711.force_N == 4.0f);
    hx711.reset_request = 1;
    HX711Poll();
    assert(!hx711.reset_request && hx711.status == HX711_WAITING);
    assert(hx711.zero_offset == 1000 && hx711.counts_per_N == 100);
    assert(!hx711.force_valid && sck == 0);

    // Tare cannot mix samples from opposite sides of an outage.
    hx711.tare_request = 1;
    for (int i = 0; i < 8; ++i) Feed(100);
    tick += 1000;
    HX711Poll();
    assert(hx711.tare_samples == 0);
    for (int i = 0; i < 16; ++i) Feed(-200);
    assert(hx711.zero_offset == -200 && hx711.zero_valid);

    // Millisecond counter wrap must not cause a false timeout.
    Init();
    tick = UINT32_MAX - 150;
    Feed(1);
    tick += 200;
    HX711Poll();
    assert(hx711.online && hx711.age_ms == 200);
    puts("HX711 tests passed: GPIO, 25 clocks, IRQ restore, signed ADC, filter, tare, calibration, faults, recovery, tick wrap");
}
