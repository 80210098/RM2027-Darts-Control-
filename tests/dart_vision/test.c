#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "dart_vision.h"
#include "robot_def.h"
static uint32_t now;
static uint32_t seq;
static uint32_t session=1234567;
static DartVisionFeedback fb;
static void step(void){(void)DartVisionStep(1,1,&fb,now);}
static void send_frame(DVFrame f)
{ uint8_t bytes[DV_PACKET_SIZE];DVEncode(&f,bytes);DartVisionReceive(bytes,7);DartVisionReceive(bytes+7,DV_PACKET_SIZE-7); }
static void heartbeat(void)
{ DVFrame f={0};f.type=DV_HEARTBEAT;f.session=session;f.sequence=++seq;send_frame(f);step(); }
static void start(uint32_t tick)
{
 DartVisionInit();now=tick;seq=0;session=1234567;
 fb=(DartVisionFeedback){.angle_deg=2,.rate_dps=0,.min_deg=-6,.max_deg=6,.ready=1,.epoch=7};
 DVFrame f={0};f.type=DV_HELLO;f.session=session;f.sequence=seq;send_frame(f);step();
 now+=DART_VISION_SETTLE_MS;heartbeat();assert(dart_vision.capture_ready);
}
static DVFrame observation(int32_t error)
{
 DVFrame f={0};f.type=DV_OBSERVATION;f.session=session;f.sequence=++seq;
 f.ticket=dart_vision.ticket;f.tick=dart_vision.ticket_tick;f.yaw=error;f.flags=DV_TARGET_VALID;f.auxiliary=60;return f;
}
static void protocol(void)
{
 assert(DVCRC((const uint8_t *)"123456789",9)==0x29b1);
 DVFrame f={0};f.type=DV_OBSERVATION;f.session=0x12345678;f.sequence=0xffffffffu;f.yaw=-1234;f.auxiliary=60;
 uint8_t bytes[DV_PACKET_SIZE];DVEncode(&f,bytes);DVFrame out;assert(DVDecode(bytes,&out));
 assert(out.yaw==-1234 && out.session==f.session && out.sequence==f.sequence);
 DVParser p={0};int count=0;
 for(unsigned i=0;i<21;++i)count+=DVPush(&p,0xa5,&out);
 bytes[27]^=1;for(unsigned i=0;i<DV_PACKET_SIZE;++i)count+=DVPush(&p,bytes[i],&out);assert(count==0);
 bytes[27]^=1;
 for(unsigned j=0;j<2;++j)for(unsigned i=0;i<DV_PACKET_SIZE;++i)count+=DVPush(&p,bytes[i],&out);
 assert(count==2 && out.yaw==-1234);
}
static void once_and_freshness(void)
{
 start(1000);DVFrame f=observation(1000);send_frame(f);step();
 assert(dart_vision.accepted==1 && fabsf(dart_vision.target_deg-2.25f)<1e-6f);
 send_frame(f);for(unsigned i=0;i<200;++i)step();
 assert(dart_vision.accepted==1 && fabsf(dart_vision.target_deg-2.25f)<1e-6f);
 // A newer duplicate of an already consumed ticket cannot accumulate either.
 f.sequence=++seq;send_frame(f);step();assert(dart_vision.accepted==1);
 now+=DART_VISION_LINK_TIMEOUT_MS+1;step();assert(!dart_vision.link_online);
 assert(fabsf(dart_vision.target_deg-fb.angle_deg)<1e-6f && !dart_vision.capture_ready);
}
static void rejection(void)
{
 start(10);DVFrame f=observation(100);f.session++;send_frame(f);step();assert(!dart_vision.accepted);
 f=observation(100);f.tick++;send_frame(f);step();assert(!dart_vision.accepted);
 f=observation(100);fb.rate_dps=0.1f;send_frame(f);step();assert(!dart_vision.accepted && !dart_vision.capture_ready);
 start(10);f=observation(100);fb.angle_deg+=0.1f;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(100);fb.epoch++;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(100);f.flags=0;send_frame(f);step();assert(!dart_vision.accepted && !dart_vision.capture_ready);
 start(10);f=observation(100);f.auxiliary=501;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(10001);send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(100);now+=501;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(100);send_frame(f);(void)DartVisionStep(1,0,&fb,now);assert(!dart_vision.accepted);
 start(10);f=observation(100);send_frame(f);(void)DartVisionStep(0,1,&fb,now);assert(!dart_vision.accepted);
 start(10);f=observation(100);fb.ready=0;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(1000);fb.max_deg=2.1f;send_frame(f);step();assert(!dart_vision.accepted);
 start(10);f=observation(10);send_frame(f);step();assert(dart_vision.aligned && dart_vision.target_deg==2);
}
static void recovery(void)
{
 start(10);uint8_t trash[600]={0};DartVisionReceive(trash,sizeof(trash));step();
 assert(dart_vision.overflow && !dart_vision.link_online && !dart_vision.capture_ready);
 heartbeat();assert(!dart_vision.link_online);
 DVFrame hello={0};hello.type=DV_HELLO;hello.session=++session;hello.sequence=0;seq=0;send_frame(hello);step();
 now+=DART_VISION_SETTLE_MS;heartbeat();assert(dart_vision.capture_ready);
 start(0xffffff00u);DVFrame f=observation(-100);now+=100;send_frame(f);step();
 assert(dart_vision.accepted==1 && dart_vision.target_deg<2);
 // Sequence wrapping uses half-range modular ordering.
 start(10);hello.type=DV_HELLO;hello.session=session;hello.sequence=0xfffffffeu;send_frame(hello);step();
 now+=DART_VISION_SETTLE_MS;seq=0xffffffffu;heartbeat();assert(dart_vision.link_online);
 f=observation(100);send_frame(f);step();assert(dart_vision.accepted==1);
}
int main(void)
{ protocol();once_and_freshness();rejection();recovery();puts("dart vision protocol/control tests passed"); }
