#include "hx711.h"

#include <math.h>
#include "main.h"
#include "bsp_dwt.h"

#define HX711_PORT GPIOB
#define HX711_SCK_PIN GPIO_PIN_13
#define HX711_DT_PIN GPIO_PIN_14

volatile HX711Debug hx711;
static int32_t samples[HX711_FILTER_SAMPLES];
static int64_t sample_sum, tare_sum;
static uint32_t last_activity_ms;
static uint8_t sample_index, sample_size;

static void ClearAverages(void)
{
    sample_sum = 0;
    sample_index = 0;
    sample_size = 0;
    tare_sum = 0;
    hx711.tare_samples = 0;
}

static void Invalidate(void)
{
    hx711.data_valid = 0;
    hx711.force_valid = 0;
    hx711.force_N = NAN;
    hx711.mass_kg = NAN;
}

static void ResetConverter(void)
{
    /* >60 us 高电平掉电，再拉低复位到 A/128；不在这里等待转换。 */
    HAL_GPIO_WritePin(HX711_PORT, HX711_SCK_PIN, GPIO_PIN_SET);
    DWT_Delay(0.000080f);
    HAL_GPIO_WritePin(HX711_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
    last_activity_ms = HAL_GetTick();
    hx711.last_sample_ms = 0;
    hx711.age_ms = 0;
    hx711.status = HX711_WAITING;
    hx711.online = 0;
    hx711.tare_busy = 0;
    hx711.tare_request = 0;
    Invalidate();
    ClearAverages();
}

/* 仅在每个时钟的高电平期间屏蔽中断，防止被抢占超过 60 us 而掉电。
 * 低电平可任意延长。禁止在此函数中打断点/单步；调试暂停后用 reset_request。 */
static uint32_t ClockBit(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_GPIO_WritePin(HX711_PORT, HX711_SCK_PIN, GPIO_PIN_SET);
    DWT_Delay(0.000002f);
    uint32_t bit = HAL_GPIO_ReadPin(HX711_PORT, HX711_DT_PIN) == GPIO_PIN_SET;
    HAL_GPIO_WritePin(HX711_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
    __set_PRIMASK(primask);
    DWT_Delay(0.000002f);
    return bit;
}

static void UpdateForce(void)
{
    float scale = hx711.counts_per_N;
    hx711.net_counts = hx711.filtered_raw - (float)hx711.zero_offset;
    hx711.force_valid = 0;
    hx711.force_N = NAN;
    hx711.mass_kg = NAN;
    if (hx711.data_valid && hx711.zero_valid && !hx711.tare_busy &&
        isfinite(scale) && fabsf(scale) > 0.000001f) {
        float force = hx711.net_counts / scale;
        if (isfinite(force)) {
            hx711.force_N = force;
            hx711.mass_kg = force / 9.80665f;
            hx711.force_valid = 1;
        }
    }
}

void HX711Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(HX711_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
    gpio.Pin = HX711_SCK_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(HX711_PORT, &gpio);
    gpio.Pin = HX711_DT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP; // 未接模块时保持未就绪，不误读成零
    HAL_GPIO_Init(HX711_PORT, &gpio);

    hx711 = (HX711Debug){
        .zero_offset = HX711_ZERO_OFFSET_DEFAULT,
        .zero_valid = HX711_ZERO_VALID_DEFAULT,
        .counts_per_N = HX711_COUNTS_PER_N_DEFAULT,
    };
    ResetConverter();
}

void HX711Poll(void)
{
    if (hx711.reset_request) {
        hx711.reset_request = 0;
        ResetConverter();
        return;
    }
    if (hx711.tare_request) {
        hx711.tare_request = 0;
        hx711.tare_busy = 1;
        hx711.zero_valid = 0;
        tare_sum = 0;
        hx711.tare_samples = 0;
    }

    uint32_t now = HAL_GetTick();
    hx711.age_ms = now - last_activity_ms;
    hx711.dout = HAL_GPIO_ReadPin(HX711_PORT, HX711_DT_PIN) == GPIO_PIN_SET;
    if (hx711.age_ms >= HX711_TIMEOUT_MS) {
        hx711.status = HX711_TIMEOUT;
        hx711.online = 0;
        Invalidate();
        ClearAverages(); // 恢复后丢弃断线前的滤波/去皮样本
    }
    if (hx711.dout) {
        UpdateForce();
        return;
    }

    DWT_Delay(0.000002f); // 数据就绪下降沿至第一个时钟至少 0.1 us
    uint32_t bits = 0;
    for (uint8_t i = 0; i < 24; ++i)
        bits = (bits << 1) | ClockBit();
    (void)ClockBit(); // 第 25 个脉冲：下一次仍为 A 通道 128 倍

    hx711.dout = HAL_GPIO_ReadPin(HX711_PORT, HX711_DT_PIN) == GPIO_PIN_SET;
    if (!hx711.dout) { // 25 个脉冲后应回高；可识别 DT 对地短路/部分时序异常
        hx711.frame_errors++;
        hx711.status = HX711_FRAME_ERROR;
        hx711.online = 0;
        Invalidate();
        ClearAverages();
        return;
    }

    /* 避免对负数右移的实现依赖，明确扩展 24 位二进制补码。 */
    int32_t raw = (int32_t)(bits & 0x7fffffu);
    if (bits & 0x800000u)
        raw -= 0x800000;
    hx711.raw = raw;
    hx711.sample_count++;
    last_activity_ms = HAL_GetTick();
    hx711.last_sample_ms = last_activity_ms;
    hx711.age_ms = 0;
    hx711.online = 1;
    if (raw == 8388607 || raw == -8388608) {
        hx711.status = HX711_SATURATED;
        Invalidate();
        ClearAverages();
        return;
    }

    if (sample_size == HX711_FILTER_SAMPLES)
        sample_sum -= samples[sample_index];
    else
        sample_size++;
    samples[sample_index] = raw;
    sample_sum += raw;
    sample_index = (sample_index + 1u) % HX711_FILTER_SAMPLES;
    hx711.filtered_raw = (float)sample_sum / sample_size;
    hx711.status = HX711_OK;
    hx711.data_valid = 1;

    if (hx711.tare_busy) {
        tare_sum += raw;
        if (++hx711.tare_samples == HX711_FILTER_SAMPLES) {
            hx711.zero_offset = (int32_t)(tare_sum / HX711_FILTER_SAMPLES);
            hx711.zero_valid = 1;
            hx711.tare_busy = 0;
        }
    }
    UpdateForce();
}
