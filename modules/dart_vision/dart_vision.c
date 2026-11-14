#include "dart_vision.h"
#include "robot_def.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define RX_CAPACITY 512u
static uint8_t rx[RX_CAPACITY];
static volatile uint16_t rx_head,rx_tail;
static volatile uint32_t rx_overflow;
static uint32_t seen_overflow;
static DVParser parser;
static DVFrame status;
static uint32_t session,last_sequence,last_rx,ticket_counter,ticket,ticket_tick,ticket_epoch;
static uint32_t settled_since;
static uint8_t have_sequence,settling,was_selected;
static float goal,ticket_angle;
volatile DartVisionDebug dart_vision;

void DartVisionInit(void)
{
    rx_head=rx_tail=0;rx_overflow=seen_overflow=0;
    memset(&parser,0,sizeof(parser));memset(&status,0,sizeof(status));
    memset((void *)&dart_vision,0,sizeof(dart_vision));
    session=last_sequence=last_rx=ticket_counter=ticket=ticket_tick=ticket_epoch=0;
    settled_since=0;have_sequence=settling=was_selected=0;goal=ticket_angle=0;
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
static void Cancel(float angle)
{ ticket=0;settling=0;goal=angle;dart_vision.aligned=0; }
static uint8_t Pop(uint8_t *byte)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();
    uint8_t ok=rx_tail!=rx_head;
    if(ok){*byte=rx[rx_tail];rx_tail=(uint16_t)((rx_tail+1u)%RX_CAPACITY);}
    __set_PRIMASK(mask);return ok;
}
static int Newer(uint32_t value,uint32_t old)
{ uint32_t distance=value-old;return distance!=0 && distance<0x80000000u; }

float DartVisionStep(uint8_t enabled,uint8_t selected,const DartVisionFeedback *f,uint32_t now)
{
    float angle=isfinite(f->angle_deg)?f->angle_deg:0.0f;
    uint8_t ready=f->ready && isfinite(f->angle_deg) && isfinite(f->rate_dps) &&
        isfinite(f->min_deg) && isfinite(f->max_deg) && f->min_deg<f->max_deg;
    uint8_t active=enabled && selected;
    if(!active || !was_selected || !ready)Cancel(angle);
    was_selected=active;
    /* A receive overflow invalidates the session; only a new HELLO can resume. */
    if(seen_overflow!=rx_overflow){
        uint32_t mask=__get_PRIMASK();__disable_irq();
        seen_overflow=rx_overflow;rx_tail=rx_head;
        __set_PRIMASK(mask);
        parser.count=0;session=0;have_sequence=0;Cancel(angle);
    }
    if(session && (uint32_t)(now-last_rx)>DART_VISION_LINK_TIMEOUT_MS){session=0;have_sequence=0;Cancel(angle);}
    if(ticket && (!active || !ready || ticket_epoch!=f->epoch ||
       (uint32_t)(now-ticket_tick)>DART_VISION_TICKET_TIMEOUT_MS ||
       fabsf(angle-ticket_angle)>DART_VISION_SETTLE_ANGLE_DEG ||
       fabsf(f->rate_dps)>DART_VISION_SETTLE_RATE_DPS))Cancel(angle);

    uint8_t byte;DVFrame packet;
    /* One bounded queue snapshot per cycle; a producer cannot extend this loop forever. */
    unsigned budget=RX_CAPACITY;
    while(budget-- && Pop(&byte))if(DVPush(&parser,byte,&packet)){
        ++dart_vision.received;
        if(packet.type==DV_HELLO && packet.session && packet.flags==0){
            session=packet.session;last_sequence=packet.sequence;have_sequence=1;last_rx=now;Cancel(angle);continue;
        }
        if(!session || packet.session!=session || (have_sequence && !Newer(packet.sequence,last_sequence)) ||
           (packet.type!=DV_HEARTBEAT && packet.type!=DV_OBSERVATION)){
            ++dart_vision.rejected;continue;
        }
        last_sequence=packet.sequence;have_sequence=1;last_rx=now;
        if(packet.type==DV_HEARTBEAT)continue;
        if(!active || !ready || !ticket || packet.ticket!=ticket || packet.tick!=ticket_tick){
            ++dart_vision.rejected;continue;
        }
        /* Consume this capture grant even for a missing/invalid target. */
        ticket=0;settling=0;
        if(packet.flags!=DV_TARGET_VALID || packet.auxiliary<0 ||
           (uint32_t)packet.auxiliary>DART_VISION_TICKET_TIMEOUT_MS ||
           packet.yaw> DART_VISION_MAX_ERROR_MDEG || packet.yaw< -DART_VISION_MAX_ERROR_MDEG){
            ++dart_vision.rejected;Cancel(angle);continue;
        }
        float error=(float)packet.yaw*0.001f;
        float correction=error*DART_VISION_CORRECTION_GAIN;
        correction=fmaxf(-DART_VISION_MAX_STEP_DEG,fminf(correction,DART_VISION_MAX_STEP_DEG));
        float candidate=ticket_angle+correction;
        dart_vision.error_deg=error;
        if(candidate<f->min_deg || candidate>f->max_deg){++dart_vision.rejected;Cancel(angle);continue;}
        dart_vision.aligned=fabsf(error)<=DART_VISION_DEADBAND_DEG;
        goal=dart_vision.aligned?ticket_angle:candidate;
        ++dart_vision.accepted;
    }
    uint8_t link=session!=0 && (uint32_t)(now-last_rx)<=DART_VISION_LINK_TIMEOUT_MS;
    if(!active || !ready || !link)Cancel(angle);
    else if(!ticket){
        if(fabsf(angle-goal)<=DART_VISION_SETTLE_ANGLE_DEG && fabsf(f->rate_dps)<=DART_VISION_SETTLE_RATE_DPS){
            if(!settling){settling=1;settled_since=now;}
            if((uint32_t)(now-settled_since)>=DART_VISION_SETTLE_MS){
                if(++ticket_counter==0)++ticket_counter;
                ticket=ticket_counter;ticket_tick=now;ticket_epoch=f->epoch;ticket_angle=angle;
            }
        }else settling=0;
    }
    DVFrame next={0};next.type=DV_STATUS;next.session=session;next.sequence=status.sequence+1;
    next.ticket=ticket;next.tick=ticket_tick;
    next.flags=(link?DV_LINK_ONLINE:0)|(enabled?DV_ENABLED:0)|(selected?DV_SELECTED:0)|
        (ticket?DV_CAPTURE_READY:0)|(ready?DV_YAW_READY:0)|(dart_vision.aligned?DV_ALIGNED:0);
    /* Feedback is bounded by yaw software travel; guard NaN/invalid diagnostics. */
    next.yaw=isfinite(f->angle_deg) && fabsf(f->angle_deg)<1000.0f?(int32_t)lroundf(f->angle_deg*1000):0;
    next.auxiliary=isfinite(f->rate_dps) && fabsf(f->rate_dps)<1000.0f?(int32_t)lroundf(f->rate_dps*1000):0;
    next.fault=f->fault;
    dart_vision.session=session;dart_vision.ticket=ticket;dart_vision.ticket_tick=ticket_tick;
    dart_vision.last_sequence=last_sequence;dart_vision.rx_age_ms=now-last_rx;
    dart_vision.link_online=link;dart_vision.enabled=enabled;dart_vision.selected=selected;
    dart_vision.capture_ready=ticket!=0;dart_vision.target_deg=goal;dart_vision.overflow=seen_overflow;
    uint32_t mask=__get_PRIMASK();__disable_irq();status=next;__set_PRIMASK(mask);
    return goal;
}
void DartVisionGetStatus(DVFrame *out)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();*out=status;__set_PRIMASK(mask);
}
