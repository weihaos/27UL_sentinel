#pragma once

#include "dual_yaw.h"
#include <math.h>

/* All encoder calibrations are in motor degrees. Do not widen these travel limits
 * to match the simulation without measuring the output linkage and hard stops. */
#define SMALL_ZERO_DEG     118.0f
#define SMALL_STOP_DEG      60.0f
#define PITCH_ZERO_DEG     (-76.0f)
#define PITCH_MOTOR_MIN    (-90.0f)
#define PITCH_MOTOR_MAX    (-45.0f)
#define PITCH_FEEDBACK_MARGIN_DEG 1.0f /* Feedback tolerance only. Never added to a reference. */
#define PITCH_MOTOR_PER_OUTPUT (-1.0f)
#define CV_TRANSITION_S      0.20f
#define PITCH_SUPPORT_RAMP_S 0.004f /* Cold enable only. A slower ramp trips the high-stop guard at +14° in simulation. */
/* Default: continuous absolute world yaw. Only enable for a wrapped source. */
#ifndef VISION_YAW_WRAPPED
#define VISION_YAW_WRAPPED 0
#endif

static inline float PitchOutputDeg(float motor_deg)
{
    return (motor_deg - PITCH_ZERO_DEG) / PITCH_MOTOR_PER_OUTPUT;
}

static inline float PitchMotorDeg(float output_deg)
{
    return YawPitchClamp(PITCH_ZERO_DEG + PITCH_MOTOR_PER_OUTPUT * output_deg,
                         PITCH_MOTOR_MIN, PITCH_MOTOR_MAX);
}

/* Limit before the ramp as well as at the driver so reversals leave a stop immediately. */
static inline float ReachablePitchRad(float requested)
{
    float bounded = YawPitchClamp(requested, -YP_PITCH_RANGE, YP_PITCH_RANGE);
    return YP_RAD(PitchOutputDeg(PitchMotorDeg(YP_DEG(bounded))));
}

static inline float SmallMotorDeg(float relative_deg)
{
    return SMALL_ZERO_DEG + YawPitchClamp(relative_deg, -YP_DEG(YP_SMALL_RANGE), YP_DEG(YP_SMALL_RANGE));
}

/* Only slow the approach to a reachable limit. Reversing away from it is unrestricted. */
#ifndef PITCH_BRAKE_GAIN
#define PITCH_BRAKE_GAIN 2.5f
#endif
static inline float PitchApproach(float ref, float goal, float dt)
{
    const float limit = ReachablePitchRad(goal > ref ? YP_PITCH_RANGE : -YP_PITCH_RANGE);
    const float speed = fmaxf(YP_RAD(0.2f), PITCH_BRAKE_GAIN * fabsf(limit - ref));
    return ref + YawPitchClamp(goal - ref, -speed * dt, speed * dt);
}

/* weihaos/mujoco_gimbal @ 964c9d57, big_small_yaw_control. The speed PI in the
 * model takes rad/s and returns N m. The firmware PI integrates in seconds.
 * 24 V full scale is an equivalent voltage convention, not a current limit. */
#define GM_BUS_V                24.0f
#define GM_PHASE_OHM            1.8f
#define GM_TORQUE_NM_PER_A      0.741f
#define GM_RAW_PER_NM(full)     ((full) * GM_PHASE_OHM / (GM_BUS_V * GM_TORQUE_NM_PER_A))
#define GM_SPEED_SCALE(full)    YP_RAD(GM_RAW_PER_NM(full))  /* deg/s -> rad/s */
#define LK_TORQUE_NM_PER_A      0.41f
#define LK_PROTOCOL_RANGE_A     32.0f /* LK 0x280. Verify the actual driver revision. */
#define LK_MODEL_LIMIT_A        1.4f
#define LK_RAW_PER_NM(full)     ((full) / (LK_PROTOCOL_RANGE_A * LK_TORQUE_NM_PER_A))
#define LK_WORK_LIMIT(full)     ((full) * LK_MODEL_LIMIT_A / LK_PROTOCOL_RANGE_A)

/* Zero-velocity projection (drive - coupler + output), including the model's
 * 25% mechanical counterbalance. These are model estimates, not bench data.
 * Convert torque through the signed motor/output ratio exactly once. */
#ifndef PITCH_SUPPORT_SCALE
#define PITCH_SUPPORT_SCALE 1.0f
#endif
static inline float PitchGravityRaw(float motor_deg, float full_scale)
{
    const float p = YP_RAD(PitchOutputDeg(motor_deg));
    const float load_nm = -1.64827099f * cosf(p) - 0.87602241f * sinf(p);
    const float support = PITCH_SUPPORT_SCALE * load_nm * GM_RAW_PER_NM(full_scale) /
                          PITCH_MOTOR_PER_OUTPUT;
    /* Taper only an outward support term within 1 degree of a motor stop. */
    const float margin = support > 0 ? PITCH_MOTOR_MAX - motor_deg : motor_deg - PITCH_MOTOR_MIN;
    return support * YawPitchClamp(margin, 0.0f, 1.0f);
}
