#pragma once

#include "dual_yaw.h"
#include <math.h>
#include <stdint.h>

/* Finish inside the lower board's 1.35 degree follow stop window.
 * Leave room for coast and encoder jitter before follow can restart. */
#define YAW_START_WINDOW_DEG  2.0f
#define YAW_HOME_DONE_DEG     1.0f
#define YAW_HOME_SPEED_DPS   72.0f
#define YAW_HOME_ACCEL_DPS2 125.0f
#define YAW_HOME_KP           2.5f
#define YAW_HOME_DAMP_DPS     7.0f
#define YAW_HOME_DAMP_GAIN    0.5f

typedef enum {
    HOME_IDLE, HOME_READY, HOME_MOVING, HOME_COMPLETE, HOME_ABORTED
} YawHomePhase;

typedef enum {
    HOME_OK, HOME_INPUT_LOSS, HOME_CANCELLED,
    /* Keep the existing fault numbers used in debugger logs. */
    HOME_ENCODER = 4, HOME_WRONG_WAY = 5, HOME_TIMEOUT = 7
} YawHomeFault;

typedef struct {
    YawHomePhase phase;
    YawHomeFault fault;
    float offset_deg, best_deg, speed_dps, elapsed_s;
} YawHome;

static inline void YawHomeAbort(YawHome *h, YawHomeFault fault)
{
    h->phase = HOME_ABORTED;
    h->fault = fault;
    h->speed_dps = 0;
}

/* Called only while stopped, homing, or acknowledging STOP. A true return
 * permits the ordinary guard to process the switch, never grants RUN itself. */
static inline uint8_t YawStartStep(YawHome *h, uint8_t healthy, uint8_t left, uint8_t right,
                                   uint8_t sticks_neutral, uint8_t dial_neutral,
                                   float offset, float max_speed_rad_s, float dt)
{
    const float previous = h->offset_deg;
    h->offset_deg = offset;
    if (!healthy || !isfinite(offset) || !isfinite(max_speed_rad_s) || !(dt > 0 && dt < 0.010f)) {
        YawHomeAbort(h, HOME_INPUT_LOSS);
        return 0;
    }
    const float distance = fabsf(offset);
    const uint8_t still = max_speed_rad_s < YP_RAD(3.0f);
    const uint8_t aligned = distance < YAW_START_WINDOW_DEG && still;
    if (left == 2) {
        /* DOWN always removes torque. Only a healthy, neutral DOWN/DOWN
         * followed by MID/DOWN can initiate homing. */
        *h = (YawHome){.offset_deg = offset};
        if (!aligned && still && sticks_neutral && dial_neutral && right == 2) h->phase = HOME_READY;
        return aligned;
    }
    if (h->phase == HOME_IDLE) return aligned;
    if (h->phase == HOME_COMPLETE || h->phase == HOME_ABORTED) return 0;
    /* After neutral engagement, the sticks drive translation and the two GM axes. */
    if (left != 3 || right != 2 || !dial_neutral ||
        (h->phase == HOME_READY && (!still || !sticks_neutral))) {
        YawHomeAbort(h, HOME_CANCELLED);
        return 0;
    }
    /* Reject ambiguous half turns and discontinuities, including an apparent
     * jump straight to zero. Crossing raw ECD 65535/0 is continuous here. */
    if (distance >= 179.0f || fabsf(offset - previous) > 1.5f) {
        YawHomeAbort(h, HOME_ENCODER);
        return 0;
    }
    if (h->phase == HOME_READY) {
        h->phase = HOME_MOVING;
        h->best_deg = distance;
    }
    if (distance <= YAW_HOME_DONE_DEG) {
        h->speed_dps = 0;
        h->phase = HOME_COMPLETE;
        return 1;
    }
    h->elapsed_s += dt;
    h->best_deg = fminf(h->best_deg, distance);
    if (distance > h->best_deg + 0.5f) YawHomeAbort(h, HOME_WRONG_WAY);
    else if (h->elapsed_s >= 35.0f) YawHomeAbort(h, HOME_TIMEOUT);
    else {
        /* Positive IMU yaw decreases this installation's relative LK angle.
         * LKMotorControl applies the physical current sign once. */
        /* Start braking earlier at speed. The damping term can reduce the
         * requested magnitude to zero, never reverse it or latch a fault. */
        const float excess = fmaxf(0.0f, YP_DEG(max_speed_rad_s) - YAW_HOME_DAMP_DPS);
        const float rate = YAW_HOME_KP * distance - YAW_HOME_DAMP_GAIN * excess;
        const float desired = copysignf(YawPitchClamp(rate, 0.0f, YAW_HOME_SPEED_DPS), offset);
        const float step = YAW_HOME_ACCEL_DPS2 * dt;
        h->speed_dps += YawPitchClamp(desired - h->speed_dps, -step, step);
    }
    return 0;
}
