#pragma once
#include <math.h>
#include <stdint.h>

/* Rotate the measured gravity vector onto +Z. A level IMU has no unique
 * rotation axis. Avoid normalizing a zero cross product in that case. */
static inline uint8_t InitialTiltQuaternion(const float a[3], float q[4])
{
    const float xy = sqrtf(a[0] * a[0] + a[1] * a[1]);
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
    if (!isfinite(xy) || !isfinite(a[2]) || xy + fabsf(a[2]) < 1.0e-6f)
        return 0;
    if (xy < 1.0e-6f) {
        if (a[2] < 0.0f) {
            q[0] = 0.0f;
            q[1] = 1.0f;
        }
        return 1;
    }
    const float half_angle = 0.5f * atan2f(xy, a[2]);
    const float k = sinf(half_angle) / xy;
    q[0] = cosf(half_angle);
    q[1] = a[1] * k;
    q[2] = -a[0] * k;
    return 1;
}
