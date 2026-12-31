#ifndef CHASSIS_GUARD_H
#define CHASSIS_GUARD_H

#include <math.h>
#include <stdint.h>

#define CHASSIS_COMMAND_TIMEOUT_MS 50u
#define CHASSIS_FEEDBACK_TIMEOUT_MS 20u

/* Drive IDs 1..4 occupy slots 0..3, steering IDs 1..4 slots 4..7. */
typedef struct {
    uint32_t last_ms[8];
    uint8_t seen;
    uint8_t gap;
} ChassisFeedback;

static inline void ChassisFeedbackCapture(ChassisFeedback *feedback, unsigned slot, uint32_t now_ms)
{
    if (slot >= 8u) {
        feedback->gap = 1;
        return;
    }
    uint8_t bit = (uint8_t)(1u << slot);
    if ((feedback->seen & bit) &&
        (uint32_t)(now_ms - feedback->last_ms[slot]) >= CHASSIS_FEEDBACK_TIMEOUT_MS)
        feedback->gap = 1;
    feedback->last_ms[slot] = now_ms;
    feedback->seen |= bit;
}

static inline uint8_t ChassisFeedbackReady(ChassisFeedback *feedback, uint32_t now_ms)
{
    for (unsigned i = 0; i < 8u; ++i) {
        if ((uint32_t)(now_ms - feedback->last_ms[i]) >= CHASSIS_FEEDBACK_TIMEOUT_MS)
            feedback->seen &= (uint8_t)~(1u << i);
    }
    uint8_t ready = feedback->seen == 0xffu && !feedback->gap;
    feedback->gap = 0;
    return ready;
}

/* Only the motor task changes this state. A new run needs its own setpoints. */
typedef struct {
    uint32_t last_rx_ms;
    uint32_t run_id;
    uint8_t armed;
    uint8_t running;
} ChassisGuard;

static inline uint8_t ChassisCommandValid(uint32_t mode, float vx, float vy, float wz,
                                          float offset, float yaw, float yaw_speed)
{
    return mode <= 3u && isfinite(vx) && isfinite(vy) && isfinite(wz) &&
           isfinite(offset) && isfinite(yaw) && isfinite(yaw_speed);
}

static inline void ChassisGuardTrip(ChassisGuard *guard)
{
    guard->armed = 0;
    guard->running = 0;
}

static inline void ChassisGuardPoll(ChassisGuard *guard, uint32_t now_ms, uint8_t motors_ready)
{
    if (!motors_ready || (uint32_t)(now_ms - guard->last_rx_ms) >= CHASSIS_COMMAND_TIMEOUT_MS)
        ChassisGuardTrip(guard);
}

/* Called once per complete frame, in arrival order. Re-reading a cached STOP
 * after a dropout must never arm the chassis. */
static inline void ChassisGuardReceive(ChassisGuard *guard, uint32_t rx_ms,
                                       uint32_t mode, uint8_t valid, uint8_t motors_ready)
{
    ChassisGuardPoll(guard, rx_ms, motors_ready);
    if (!motors_ready || !valid || mode > 3u) {
        ChassisGuardTrip(guard);
        return;
    }
    guard->last_rx_ms = rx_ms;
    if (mode == 0u) {
        guard->armed = 1;
        guard->running = 0;
    } else if (guard->armed && !guard->running) {
        guard->running = 1;
        if (++guard->run_id == 0u) guard->run_id = 1u; // zero denotes stopped targets
    }
}

static inline uint8_t ChassisGuardTargetsReady(ChassisGuard *guard, uint32_t now_ms,
                                                uint32_t run_id, uint32_t source_ms)
{
    if (!guard->running || guard->run_id != run_id)
        return 0;
    if ((uint32_t)(now_ms - source_ms) >= CHASSIS_COMMAND_TIMEOUT_MS) {
        ChassisGuardTrip(guard);
        return 0;
    }
    return 1;
}

#endif
