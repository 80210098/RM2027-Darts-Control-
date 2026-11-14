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
    uint32_t session, ticket, ticket_tick, received, accepted, rejected, overflow;
    uint32_t last_sequence, rx_age_ms;
    float target_deg, error_deg;
    uint8_t link_online, selected, enabled, capture_ready, aligned;
} DartVisionDebug;
extern volatile DartVisionDebug dart_vision;
void DartVisionInit(void);
/* IRQ producer: bounded copy only; parsing and all control run in launch task. */
void DartVisionReceive(const uint8_t *bytes, size_t size);
/* Returns absolute frame target. Manual caller ignores it. Never changes other axes. */
float DartVisionStep(uint8_t enabled,uint8_t selected,const DartVisionFeedback *feedback,uint32_t now_ms);
void DartVisionGetStatus(DVFrame *out);
/* USB adapter: init registers callbacks before the USB device is started; poll in default task. */
void DartVisionUSBInit(void);
void DartVisionUSBPoll(uint32_t now_ms);
#endif
