#ifndef DART_VISION_H
#define DART_VISION_H
#include "dart_vision_protocol.h"
typedef struct {
    float angle_deg, rate_dps, min_deg, max_deg;
    uint32_t epoch;
    uint16_t fault;
    uint8_t ready;
} DartVisionFeedback;
typedef struct {
    uint32_t received, accepted, rejected, overflow, rx_age_ms;
    float target_deg, received_yaw_deg;
    uint8_t link_online, selected, enabled;
} DartVisionDebug;
extern volatile DartVisionDebug dart_vision;
void DartVisionInit(void);
void DartVisionReceive(const uint8_t *bytes, size_t size);
/* Host yaw is an absolute target relative to the established mechanical zero, degrees. */
float DartVisionStep(uint8_t enabled,uint8_t selected,const DartVisionFeedback *feedback,uint32_t now_ms);
/* Encoder-estimated mechanical yaw; valid in manual mode too, expires after 100 ms. */
uint8_t DartVisionGetYawSnapshot(float *yaw_deg,uint32_t now_ms);
void DartVisionUSBInit(void);
void DartVisionUSBPoll(uint32_t now_ms);
#endif
