#ifndef DART_VISION_PROTOCOL_H
#define DART_VISION_PROTOCOL_H
/* Wire v1: fixed 40 bytes, little endian, angles in 0.001 degree.
 * This exact header is shared with the Linux vision application. No packed structs. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define DV_PACKET_SIZE 40u
#define DV_HELLO 1u
#define DV_HEARTBEAT 2u
#define DV_OBSERVATION 3u
#define DV_STATUS 0x81u
#define DV_TARGET_VALID 1u
#define DV_LINK_ONLINE 1u
#define DV_ENABLED 2u
#define DV_SELECTED 4u
#define DV_CAPTURE_READY 8u
#define DV_YAW_READY 16u
#define DV_ALIGNED 32u

typedef struct {
    uint8_t type;
    uint16_t flags;
    uint32_t session, sequence, ticket, tick;
    int32_t yaw, auxiliary;
    uint16_t fault;
} DVFrame;
typedef struct { uint8_t bytes[DV_PACKET_SIZE]; size_t count; } DVParser;
static inline uint16_t DVRead16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8); }
static inline uint32_t DVRead32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24; }
static inline int32_t DVReadSigned(const uint8_t *p)
{ uint32_t bits=DVRead32(p); int32_t value; memcpy(&value,&bits,4); return value; }
static inline void DVWrite16(uint8_t *p,uint16_t v)
{ p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
static inline void DVWrite32(uint8_t *p,uint32_t v)
{ for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(v>>(8*i)); }
/* CRC-16/CCITT-FALSE: poly=0x1021, init=0xffff, no xor/reflection. */
static inline uint16_t DVCRC(const uint8_t *p,size_t size)
{
    uint16_t crc=0xffffu;
    for(size_t i=0;i<size;++i){crc^=(uint16_t)p[i]<<8;
        for(unsigned b=0;b<8;++b)crc=(uint16_t)((crc&0x8000u)?((uint32_t)crc<<1)^0x1021u:(uint32_t)crc<<1);}
    return crc;
}
static inline void DVEncode(const DVFrame *f,uint8_t *p)
{
    memset(p,0,DV_PACKET_SIZE);p[0]=0xa5;p[1]=0x5a;p[2]=1;p[3]=f->type;
    DVWrite16(p+4,DV_PACKET_SIZE);DVWrite16(p+6,f->flags);
    DVWrite32(p+8,f->session);DVWrite32(p+12,f->sequence);DVWrite32(p+16,f->ticket);
    DVWrite32(p+20,f->tick);DVWrite32(p+24,(uint32_t)f->yaw);DVWrite32(p+28,(uint32_t)f->auxiliary);
    DVWrite16(p+32,f->fault);DVWrite16(p+38,DVCRC(p,38));
}
static inline int DVDecode(const uint8_t *p,DVFrame *f)
{
    if(p[0]!=0xa5 || p[1]!=0x5a || p[2]!=1 || DVRead16(p+4)!=DV_PACKET_SIZE ||
       DVRead32(p+34)!=0 || DVRead16(p+38)!=DVCRC(p,38))return 0;
    f->type=p[3];f->flags=DVRead16(p+6);f->session=DVRead32(p+8);f->sequence=DVRead32(p+12);
    f->ticket=DVRead32(p+16);f->tick=DVRead32(p+20);f->yaw=DVReadSigned(p+24);
    f->auxiliary=DVReadSigned(p+28);f->fault=DVRead16(p+32);return 1;
}
/* Sliding resynchronization also handles partial/coalesced USB/serial reads. */
static inline int DVPush(DVParser *p,uint8_t byte,DVFrame *out)
{
    p->bytes[p->count++]=byte;
    if(p->count<DV_PACKET_SIZE)return 0;
    if(DVDecode(p->bytes,out)){p->count=0;return 1;}
    memmove(p->bytes,p->bytes+1,DV_PACKET_SIZE-1);p->count=DV_PACKET_SIZE-1;return 0;
}
#endif
