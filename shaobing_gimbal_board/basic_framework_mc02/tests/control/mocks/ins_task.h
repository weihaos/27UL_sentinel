#pragma once
#include <stdint.h>
typedef struct { float Gyro[3], Accel[3], Roll, Pitch, Yaw, YawTotalAngle; } attitude_t;
attitude_t *INS_Init(void);
uint8_t INS_YawValid(void);
uint8_t INS_ConsumeYawLoss(void);
