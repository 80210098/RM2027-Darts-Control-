#include "ins_quaternion.h"
#include "main.h"
#include <math.h>
#include <string.h>
static float latest[4];
static uint32_t updated;
static uint8_t valid;
void INS_InvalidateQuaternion(void)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();valid=0;__set_PRIMASK(mask);
}
void INS_PublishQuaternion(const float q[4],uint32_t now)
{
    float norm2=0;
    for(unsigned i=0;i<4;++i){if(!isfinite(q[i])){INS_InvalidateQuaternion();return;}norm2+=q[i]*q[i];}
    if(!isfinite(norm2) || norm2<0.5f || norm2>1.5f){INS_InvalidateQuaternion();return;}
    float normalized[4],inverse=1.0f/sqrtf(norm2);
    for(unsigned i=0;i<4;++i)normalized[i]=q[i]*inverse;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    memcpy(latest,normalized,sizeof(latest));updated=now;valid=1;__set_PRIMASK(mask);
}
uint8_t INS_GetQuaternionSnapshot(float q[4],uint32_t now)
{
    if(!q)return 0;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    uint8_t ok=valid && (uint32_t)(now-updated)<=100u;
    if(ok)memcpy(q,latest,sizeof(latest));
    __set_PRIMASK(mask);return ok;
}
