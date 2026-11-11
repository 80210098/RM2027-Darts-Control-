#ifndef HX711_H
#define HX711_H

#include <stdint.h>

/* C 板 U17 可配置 I/O：3=PB13/SCK，7=PB14/DT，4=3.3V，2=GND。
 * 固定 A 通道 / 128 倍。不得同时启用 SPI2。
 * 标定后可把实测参数填在这里；默认只提供 ADC 读数，不声称已测得牛顿值。 */
#define HX711_ZERO_OFFSET_DEFAULT 0
#define HX711_ZERO_VALID_DEFAULT 0u
#define HX711_COUNTS_PER_N_DEFAULT 0.0f
#define HX711_FILTER_SAMPLES 16u
#define HX711_TIMEOUT_MS 1000u

typedef enum {
    HX711_WAITING = 0,
    HX711_OK = 1,
    HX711_TIMEOUT = 2,
    HX711_SATURATED = 3,
    HX711_FRAME_ERROR = 4,
} HX711Status;

/* Ozone Watch 中添加 hx711；只写 tare_request、counts_per_N、zero_offset、
 * zero_valid。reset_request=1 可在中断采样/单步之后重新同步芯片。 */
typedef struct {
    int32_t raw;
    float filtered_raw;
    int32_t zero_offset;
    float net_counts;
    float counts_per_N; // (加载读数 - 零点) / 已知拉力 N，可为负数
    float force_N;     // 无效时 NaN
    float mass_kg;     // force_N / 9.80665，等效悬挂质量
    uint32_t sample_count;
    uint32_t last_sample_ms;
    uint32_t age_ms;
    uint32_t frame_errors;
    HX711Status status;
    uint8_t online;
    uint8_t data_valid;
    uint8_t force_valid;
    uint8_t zero_valid;
    uint8_t dout;
    uint8_t tare_request; // 写 1，平均随后 16 个有效样本作为零点
    uint8_t tare_busy;
    uint8_t tare_samples;
    uint8_t reset_request; // 写 1，保留标定并复位 HX711，取消进行中的去皮
} HX711Debug;

extern volatile HX711Debug hx711;

/* Init 在 BSPInit/DWT_Init 后调用；Poll 只允许一个任务调用。 */
void HX711Init(void);
void HX711Poll(void);

#endif
