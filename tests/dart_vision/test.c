#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "dart_vision.h"
#include "robot_def.h"
#include "ins_quaternion.h"
#include "bsp_usb.h"
USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static USBCallback usb_receive;
static uint8_t usb_rx[64],usb_tx[DV_FEEDBACK_SIZE];
static uint8_t *pending_usb_tx;
static unsigned usb_sent;
uint8_t *USBInit(USB_Init_Config_s config)
{ usb_receive=config.rx_cbk;return usb_rx; }
uint8_t CDC_Transmit_FS(uint8_t *bytes,uint16_t size)
{
 assert(size==DV_FEEDBACK_SIZE);memcpy(usb_tx,bytes,size);
 pending_usb_tx=bytes;++usb_sent;cdc.TxState=1;return USBD_OK;
}
static DartVisionFeedback fb;
static uint32_t now;
static void step(void){(void)DartVisionStep(1,1,&fb,now);}
static void send_yaw(float yaw)
{ uint8_t bytes[DV_YAW_SIZE];DVEncodeYaw(yaw,bytes);DartVisionReceive(bytes,3);DartVisionReceive(bytes+3,DV_YAW_SIZE-3); }
static void start(uint32_t tick)
{
 DartVisionInit();now=tick;
 fb=(DartVisionFeedback){.angle_deg=2,.rate_dps=0,.min_deg=-6,.max_deg=6,.ready=1,.epoch=7};step();
}
static void protocol(void)
{
 assert(sizeof(float)==4 && DV_YAW_SIZE==8 && DV_FEEDBACK_SIZE==8);
 assert(DVCRC((const uint8_t *)"123456789",9)==0x29b1);
 uint8_t bytes[DV_MAX_SIZE];float yaw;
 DVEncodeYaw(-0.25f,bytes);assert(bytes[0]==0x5a && bytes[1]==0xa5);
 assert(bytes[2]==0 && bytes[3]==0 && bytes[4]==0x80 && bytes[5]==0xbe);
 assert(DVDecodeYaw(bytes,&yaw) && yaw==-0.25f);
 DVParser p={0};int count=0;
 for(unsigned i=0;i<17;++i)count+=DVPushYaw(&p,0xa5,&yaw);
 bytes[4]^=1;for(unsigned i=0;i<DV_YAW_SIZE;++i)count+=DVPushYaw(&p,bytes[i],&yaw);assert(!count);
 bytes[4]^=1;
 for(unsigned j=0;j<2;++j)for(unsigned i=0;i<DV_YAW_SIZE;++i)count+=DVPushYaw(&p,bytes[i],&yaw);
 assert(count==2 && yaw==-0.25f);
 DVEncodeYawFeedback(1.25f,bytes);
 assert(bytes[0]==0xa5 && bytes[1]==0x5a && bytes[2]==0 && bytes[3]==0 && bytes[4]==0xa0 && bytes[5]==0x3f);
 assert(DVDecodeYawFeedback(bytes,&yaw) && yaw==1.25f);
 assert(!DVDecodeYaw(bytes,&yaw)); // distinct direction headers
 p=(DVParser){0};count=0;
 for(unsigned i=0;i<7;++i)count+=DVPushYawFeedback(&p,0x5a,&yaw);
 for(unsigned j=0;j<2;++j)for(unsigned i=0;i<DV_FEEDBACK_SIZE;++i)count+=DVPushYawFeedback(&p,bytes[i],&yaw);
 assert(count==2 && yaw==1.25f);
 bytes[4]^=1;assert(!DVDecodeYawFeedback(bytes,&yaw));
}
static void absolute_and_timeout(void)
{
 start(1000);send_yaw(2.1f);step();assert(dart_vision.accepted==1 && dart_vision.target_deg==2.1f);
 for(unsigned i=0;i<100;++i){send_yaw(2.1f);++now;step();assert(dart_vision.target_deg==2.1f);}
 assert(dart_vision.link_online && dart_vision.accepted==101);
 now+=DART_VISION_LINK_TIMEOUT_MS+1;step();assert(!dart_vision.link_online && dart_vision.target_deg==2);
 send_yaw(-1);step();assert(dart_vision.target_deg==-1 && dart_vision.link_online);
}
static void rejection(void)
{
 start(10);send_yaw(NAN);step();assert(!dart_vision.accepted && dart_vision.rejected==1);
 send_yaw(INFINITY);step();send_yaw(6.1f);step();send_yaw(-6.1f);step();assert(dart_vision.rejected==4);
 send_yaw(6);step();assert(dart_vision.target_deg==6);send_yaw(-6);step();assert(dart_vision.target_deg==-6);
 send_yaw(1);(void)DartVisionStep(1,0,&fb,now);assert(!dart_vision.link_online && dart_vision.target_deg==2);
 send_yaw(1);step();assert(dart_vision.target_deg==2); // mode transition flushes queued bytes
 send_yaw(1);step();assert(dart_vision.target_deg==1);
 send_yaw(3);fb.epoch++;step();assert(dart_vision.target_deg==2 && !dart_vision.link_online);
 send_yaw(1);fb.ready=0;step();assert(dart_vision.target_deg==2);
 fb.ready=1;send_yaw(1);step();assert(!dart_vision.link_online);
 send_yaw(1);step();assert(dart_vision.link_online);
 send_yaw(1);(void)DartVisionStep(0,1,&fb,now);assert(!dart_vision.link_online);
 start(10);uint8_t trash[600]={0};DartVisionReceive(trash,sizeof(trash));step();
 assert(dart_vision.overflow && !dart_vision.link_online);
 send_yaw(1);step();assert(dart_vision.link_online);
 start(0xfffffff0u);send_yaw(1);step();now+=100;step();assert(dart_vision.link_online);
 now+=501;step();assert(!dart_vision.link_online);
}
static void encoder_snapshot(void)
{
 float yaw=-99;DartVisionInit();assert(!DartVisionGetYawSnapshot(&yaw,0));
 start(100);assert(DartVisionGetYawSnapshot(&yaw,100) && yaw==2);
 send_yaw(4);step();assert(dart_vision.target_deg==4);
 assert(DartVisionGetYawSnapshot(&yaw,100) && yaw==2); // measurement, not target
 (void)DartVisionStep(0,0,&fb,101); // feedback remains available in manual/disabled
 assert(DartVisionGetYawSnapshot(&yaw,201) && yaw==2);
 assert(!DartVisionGetYawSnapshot(&yaw,202) && !DartVisionGetYawSnapshot(NULL,101));
 fb.ready=0;step();assert(!DartVisionGetYawSnapshot(&yaw,now));
 fb.ready=1;fb.angle_deg=NAN;step();assert(!DartVisionGetYawSnapshot(&yaw,now));
 fb.angle_deg=1;fb.fault=1;step();assert(!DartVisionGetYawSnapshot(&yaw,now));
 fb.fault=0;fb.epoch++;step();assert(DartVisionGetYawSnapshot(&yaw,now) && yaw==1);
 start(0xfffffff0u);assert(DartVisionGetYawSnapshot(&yaw,20));
 assert(!DartVisionGetYawSnapshot(&yaw,100));
}
static void imu_snapshot(void)
{
 float q[4]={1,0,0,0},out[4];INS_InvalidateQuaternion();assert(!INS_GetQuaternionSnapshot(out,0));
 INS_PublishQuaternion(q,100);assert(INS_GetQuaternionSnapshot(out,200));assert(!INS_GetQuaternionSnapshot(out,201));
 q[0]=NAN;INS_PublishQuaternion(q,201);assert(!INS_GetQuaternionSnapshot(out,201));
 memset(q,0,sizeof(q));INS_PublishQuaternion(q,300);assert(!INS_GetQuaternionSnapshot(out,300));
 q[0]=1.1f;INS_PublishQuaternion(q,0xfffffff0u);assert(INS_GetQuaternionSnapshot(out,20) && fabsf(out[0]-1)<1e-6f);
 assert(!INS_GetQuaternionSnapshot(NULL,20));
}
static void usb_transport(void)
{
 start(1000);DartVisionUSBInit();assert(usb_receive);
 hUsbDeviceFS=(USBD_HandleTypeDef){.dev_state=USBD_STATE_CONFIGURED,.pClassData=&cdc};
 DVEncodeYaw(2.1f,usb_rx);usb_receive(3);
 memmove(usb_rx,usb_rx+3,DV_YAW_SIZE-3);usb_receive(DV_YAW_SIZE-3);step();
 assert(dart_vision.accepted==1 && dart_vision.target_deg==2.1f);
 DartVisionUSBPoll(now);float measured;
 assert(usb_sent==1 && DVDecodeYawFeedback(usb_tx,&measured) && measured==2);
 uint8_t in_flight[DV_FEEDBACK_SIZE];memcpy(in_flight,pending_usb_tx,sizeof(in_flight));
 now+=20;fb.angle_deg=3;step();DartVisionUSBPoll(now);
 assert(usb_sent==1 && memcmp(in_flight,pending_usb_tx,sizeof(in_flight))==0);
 cdc.TxState=0;DartVisionUSBPoll(now);
 assert(usb_sent==2 && DVDecodeYawFeedback(usb_tx,&measured) && measured==3);
 cdc.TxState=0;now+=20;fb.ready=0;step();DartVisionUSBPoll(now);assert(usb_sent==2);
 fb.ready=1;step();now+=101;DartVisionUSBPoll(now);assert(usb_sent==2);
 now++;(void)DartVisionStep(1,0,&fb,now);DVEncodeYaw(-1,usb_rx);usb_receive(DV_YAW_SIZE);
 (void)DartVisionStep(1,0,&fb,now);assert(!dart_vision.link_online && dart_vision.target_deg==3);
}
int main(void)
{protocol();absolute_and_timeout();rejection();encoder_snapshot();imu_snapshot();usb_transport();puts("PASS encoder yaw feedback/target protocol, USB receive callback and transmit, absolute target/idempotence, manual transition, timeout, invalid frames, IMU snapshot");}
