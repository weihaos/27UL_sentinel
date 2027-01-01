#pragma once

#include "chassis_guard.h"

/* Offset and rate are in degrees and degrees/s. Convert once at the mixer.
 * The old 2 degree switch could jump directly from standstill to 8 deg/s. */
#define FOLLOW_START_DEG  2.6f
#define FOLLOW_STOP_DEG   1.35f
#define FOLLOW_FULL_DEG   5.0f
#define FOLLOW_ACCEL_DPS2 480.0f

typedef struct {
    uint32_t run_id, last_ms;
    float dps;
    uint8_t active;
} ChassisFollow;

static inline float ChassisFollowStep(ChassisFollow *s, float offset, uint32_t run_id, uint32_t now_ms)
{
    uint32_t elapsed = now_ms - s->last_ms;
    const float angle = fabsf(offset);
    if (!isfinite(offset) || angle <= FOLLOW_STOP_DEG) {
        *s = (ChassisFollow){0};
        return 0.0f;
    }
    /* Never resume an old rate on rearm, a scheduling gap or a sign change. */
    if (!s->active || s->run_id != run_id || elapsed >= CHASSIS_COMMAND_TIMEOUT_MS ||
        s->dps * offset > 0.0f) {
        *s = (ChassisFollow){0};
        if (angle < FOLLOW_START_DEG) return 0.0f;
        s->active = 1;
        s->run_id = run_id;
        elapsed = 5u;  /* One chassis task period on entry. */
    }
    s->last_ms = now_ms;
    const float weight = fminf(1.0f, (angle - FOLLOW_STOP_DEG) / (FOLLOW_FULL_DEG - FOLLOW_STOP_DEG));
    const float requested = fminf(160.0f, 4.0f * angle * weight);
    /* Limit acceleration only. Braking must follow the falling request immediately. */
    const float ramp = fabsf(s->dps) + FOLLOW_ACCEL_DPS2 * (0.001f * (float)elapsed);
    s->dps = -copysignf(fminf(requested, ramp), offset);
    return s->dps;
}
