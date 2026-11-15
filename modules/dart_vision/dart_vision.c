#include "dart_vision.h"
#include "robot_def.h"
#include "main.h"
#include <math.h>
#include <string.h>
#define RX_CAPACITY 512u
static uint8_t rx[RX_CAPACITY];
static volatile uint16_t rx_head,rx_tail;
static volatile uint32_t rx_overflow;
static uint32_t seen_overflow,last_rx,last_epoch;
static DVParser parser;
static uint8_t was_active,have_target;
static float goal;
static float feedback_yaw;
static uint32_t feedback_updated;
static uint8_t feedback_valid;
volatile DartVisionDebug dart_vision;
void DartVisionInit(void)
{
    rx_head=rx_tail=0;rx_overflow=seen_overflow=last_rx=last_epoch=0;
    memset(&parser,0,sizeof(parser));memset((void *)&dart_vision,0,sizeof(dart_vision));
    was_active=have_target=0;goal=0;
    feedback_yaw=0;feedback_updated=0;feedback_valid=0;
}
uint8_t DartVisionGetYawSnapshot(float *yaw,uint32_t now)
{
    if(!yaw)return 0;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    uint8_t ok=feedback_valid && (uint32_t)(now-feedback_updated)<=100u;
    if(ok)*yaw=feedback_yaw;
    __set_PRIMASK(mask);return ok;
}
void DartVisionReceive(const uint8_t *bytes,size_t size)
{
    if(!bytes)return;
    for(size_t i=0;i<size;++i){
        uint16_t next=(uint16_t)((rx_head+1u)%RX_CAPACITY);
        if(next==rx_tail){++rx_overflow;return;}
        rx[rx_head]=bytes[i];rx_head=next;
    }
}
static void Flush(void)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();
    rx_tail=rx_head;seen_overflow=rx_overflow;
    __set_PRIMASK(mask);parser.count=0;have_target=0;
}
static uint8_t Pop(uint8_t *byte)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();
    uint8_t ok=rx_tail!=rx_head;
    if(ok){*byte=rx[rx_tail];rx_tail=(uint16_t)((rx_tail+1u)%RX_CAPACITY);}
    __set_PRIMASK(mask);return ok;
}
float DartVisionStep(uint8_t enabled,uint8_t selected,const DartVisionFeedback *f,uint32_t now)
{
    float angle=isfinite(f->angle_deg)?f->angle_deg:0;
    uint8_t ready=f->ready && isfinite(f->angle_deg) && isfinite(f->min_deg) &&
        isfinite(f->max_deg) && f->min_deg<f->max_deg;
    /* Publish measured geometry feedback, never the goal/reference. Keep manual
     * feedback available so the host can form its first absolute visual target. */
    uint32_t mask=__get_PRIMASK();__disable_irq();
    feedback_yaw=f->angle_deg;feedback_updated=now;feedback_valid=ready && !f->fault;
    __set_PRIMASK(mask);
    uint8_t active=enabled && selected && ready;
    /* Flush pre-mode, pre-zero and overflow bytes. Re-entering requires a new frame. */
    uint8_t reset=!active || !was_active || f->epoch!=last_epoch || seen_overflow!=rx_overflow;
    if(reset){Flush();goal=angle;}
    was_active=active;last_epoch=f->epoch;
    uint8_t byte;float yaw;unsigned budget=RX_CAPACITY;
    while(active && !reset && budget-- && Pop(&byte))if(DVPushYaw(&parser,byte,&yaw)){
        ++dart_vision.received;dart_vision.received_yaw_deg=yaw;
        if(!isfinite(yaw) || yaw<f->min_deg || yaw>f->max_deg){
            ++dart_vision.rejected;have_target=0;goal=angle;continue;
        }
        goal=yaw;have_target=1;last_rx=now;++dart_vision.accepted;
    }
    if(!active || !have_target || (uint32_t)(now-last_rx)>DART_VISION_LINK_TIMEOUT_MS){
        have_target=0;goal=angle;
    }
    dart_vision.enabled=enabled;dart_vision.selected=selected;
    dart_vision.link_online=have_target;dart_vision.rx_age_ms=now-last_rx;
    dart_vision.overflow=seen_overflow;dart_vision.target_deg=goal;
    return goal;
}
