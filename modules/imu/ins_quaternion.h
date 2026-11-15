#ifndef INS_QUATERNION_H
#define INS_QUATERNION_H
#include <stdint.h>
/* q=[w,x,y,z], Hamilton rotation from BMI088 body frame to navigation frame. */
void INS_PublishQuaternion(const float q[4],uint32_t now_ms);
void INS_InvalidateQuaternion(void);
uint8_t INS_GetQuaternionSnapshot(float q[4],uint32_t now_ms);
#endif
