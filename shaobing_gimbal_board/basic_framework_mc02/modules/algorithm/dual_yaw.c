#include "dual_yaw.h"
#include <math.h>

float YawPitchClamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

float YawPitchUnwrap(float wrapped, float previous)
{
    return previous + remainderf(wrapped - previous, YP_RAD(360.0f));
}

static float slew(float from, float to, float step)
{
    return from + YawPitchClamp(to - from, -step, step);
}

void YawPitchReset(YawPitchState *s, YawPitchFeedback m)
{
    *s = (YawPitchState){
        .hold = m.big, .big_goal = m.big, .big_ref = m.big,
        .yaw_ref = m.big + m.small,
        .small_ref = YawPitchClamp(m.small, -YP_SMALL_RANGE, YP_SMALL_RANGE),
        .pitch_ref = m.pitch, .command_weight = 1.0f
    };
}

/* A healthy change of source must not cancel a travelling reference. Latch the
 * stopping point once. The planned velocity is still braked by plan_big(). */
void YawPitchBeginHold(YawPitchState *s, YawPitchFeedback m)
{
    const float total = m.big + m.small;
    const float travel = s->big_rate * fabsf(s->big_rate) / (2.0f * YP_BIG_ACCEL);
    s->hold = YawPitchClamp(m.big + travel, total - YP_SMALL_RANGE, total + YP_SMALL_RANGE);
    s->recenter = 0;
    s->recenter_weight = 0.0f;
}

/* 松杆锁住总方向后，在行程内有 small_ref - small = yaw_ref - (big + small)。
 * 只修正小轴速度，保留连续角目标和原有的 -gyro 前馈。 */
static float recenter_correction(YawPitchState *s, float small, YawPitchMode mode, float dt)
{
    const float margin = YP_SMALL_RANGE - fabsf(small) - YP_FF_HYSTERESIS;
    if ((mode != YP_RECENTER && mode != YP_HOLD) || s->small_limited || margin <= 0.0f) {
        s->recenter_weight = 0.0f;
        return 0.0f;
    }
    const float error = s->small_ref - small;
    const float active = error - YawPitchClamp(error, -YP_RECENTER_BAND, YP_RECENTER_BAND);
    if (mode == YP_RECENTER) {
        /* 首拍用当前偏差初始化两级滤波，避免把松杆前的误差当成速度。 */
        if (s->recenter_weight == 0.0f)
            s->recenter_error = s->recenter_slow = active;
        s->recenter_weight = 1.0f;
    } else {
        /* 规划到位时大轴仍可能在制动。仅接续同一次松杆，换源由 BeginHold 取消。 */
        s->recenter_weight = fmaxf(0.0f, s->recenter_weight - dt / YP_RECENTER_FADE_S);
        if (s->recenter_weight == 0.0f) return 0.0f;
    }
    s->recenter_error += dt / (YP_RECENTER_FILTER_S + dt) * (active - s->recenter_error);
    s->recenter_slow += dt / (YP_RECENTER_D_TAU_S + dt) * (s->recenter_error - s->recenter_slow);
    const float error_rate = (s->recenter_error - s->recenter_slow) / YP_RECENTER_D_TAU_S;
    const float correction = YP_RECENTER_KP * s->recenter_error + YP_RECENTER_KD * error_rate;
    /* 总角速度前馈还没退完时只用剩余预算。实测位置也要留出制动距离。 */
    const float headroom = fmaxf(0.0f, YP_YAW_RATE - fabsf(s->yaw_track_rate));
    const float limit = fminf(YP_RECENTER_RATE, fminf(headroom, margin / YP_FF_BRAKE_TIME));
    return s->recenter_weight * YawPitchClamp(correction, -limit, limit);
}

static void small_feedforward(YawPitchState *s, float relative, YawPitchFeedback m,
                              YawPitchMode mode, float dt)
{
    /* Fade before the stop. A dead zone on release prevents encoder chatter
     * from repeatedly turning the full gyro compensation on and off. */
    const float margin = YP_SMALL_RANGE - fabsf(relative);
    if (margin <= 0.0f) s->small_limited = 1;
    else if (margin >= YP_FF_HYSTERESIS) s->small_limited = 0;
    const float x = YawPitchClamp((margin - YP_FF_HYSTERESIS) / YP_FF_FADE_RANGE, 0, 1);
    /* 大轴与总角反向时相对速度可超过 100°/s。仅靠最后 5° 的平滑窗，
     * 在硬限位前可能来不及把前馈降到零。按剩余行程提前限制前馈。 */
    const float available = fmaxf(0, margin - YP_FF_HYSTERESIS) / YP_FF_BRAKE_TIME;
    const float rate = mode == YP_HOME ? 0.0f : m.big_rate;
    const float correction = recenter_correction(s, m.small, mode, dt);
    const float ff = (s->yaw_track_rate - rate + correction) * (x * x * (3.0f - 2.0f * x));
    const float desired = YawPitchClamp(ff, -available, available);
    s->small_ff = s->small_limited ? 0.0f : slew(s->small_ff, desired, YP_FF_ACCEL * dt);
}

/* Bound this step's travel plus the stopping distance at its new speed.
 * On a reversal, brake the old velocity before accelerating in the new direction. */
static void plan_big(YawPitchState *s, float dt, uint8_t vision)
{
    const float error = s->big_goal - s->big_ref;
    const float dv = YP_BIG_ACCEL * dt;
    if (fabsf(error) <= 1.0e-6f && fabsf(s->big_rate) <= dv) {
        s->big_ref = s->hold = s->big_goal;
        s->big_rate = 0.0f;
        return;
    }

    /* 视觉的最终补角仍立即分配，但加速后的大轴不能抢跑到渐入总角的前方。
     * 按当前已规划的同向行程制动。只有真正到达 big_goal 才能更新 hold。 */
    float travel = fabsf(error);
    /* 同侧视觉目标收近时允许回退到新的补角，避免被仍在前方的总角锁死。 */
    if (vision && error * (s->big_goal - s->hold) > 0.0f) {
        const float ahead = error > 0.0f ? s->yaw_ref - s->big_ref : s->big_ref - s->yaw_ref;
        travel = YawPitchClamp(ahead, 0.0f, travel);
    }
    const float braking = sqrtf(dv * dv + 2.0f * YP_BIG_ACCEL * travel) - dv;
    const float target_rate = copysignf(fminf(YP_BIG_RATE, braking), error);
    s->big_rate = slew(s->big_rate, target_rate, dv);
    s->big_ref += s->big_rate * dt;
}

uint8_t YawPitchStep(YawPitchState *s, YawPitchFeedback m, YawPitchTarget cmd,
                     YawPitchMode mode, float dt)
{
    if (!(dt > 0.0f && dt <= 0.010f) ||
        !isfinite(m.big) || !isfinite(m.small) || !isfinite(m.pitch) ||
        !isfinite(m.big_rate) || !isfinite(cmd.yaw) || !isfinite(cmd.pitch))
        return 0;

    if (mode == YP_HOME) {
        /* The LK speed loop owns the base while homing. Anchor the GM reference
         * to the moving base so a neutral stick holds its relative angle. */
        s->big_goal = s->big_ref = s->hold = m.big;
        s->yaw_ref = m.big + s->small_ref;
        s->big_rate = 0.0f;
        s->recenter = 0;
    } else if (mode == YP_VISION) {
        const float demand = cmd.yaw - s->hold;
        /* Allocate the final target immediately, before slewing the total heading. */
        s->recenter = 0;
        s->big_goal = s->hold + (demand - YawPitchClamp(demand, -YP_SMALL_RANGE, YP_SMALL_RANGE));
    } else if (mode == YP_MANUAL) {
        const float demand = cmd.yaw - m.big;
        /* 实测或已下发的同向小轴偏角均可触发，避免小轴跟踪滞后拖延接力。 */
        if ((demand >= YP_HANDOFF_TRIGGER && fmaxf(m.small, s->small_ref) >= YP_HANDOFF_TRIGGER) ||
            (demand <= -YP_HANDOFF_TRIGGER && fminf(m.small, s->small_ref) <= -YP_HANDOFF_TRIGGER))
            s->recenter = 1;
        s->big_goal = s->recenter ? cmd.yaw : s->hold;
    } else if (mode == YP_RECENTER) {
        /* 松杆时即使还没到接力角，也让大轴接过锁存的总方向。 */
        s->recenter = 1;
        s->big_goal = cmd.yaw;
    } else if (mode == YP_HOLD) {
        s->big_goal = s->hold;
        s->recenter = 0;
    } else {
        return 0;
    }
    plan_big(s, dt, mode == YP_VISION);
    if (s->recenter && s->big_rate == 0.0f && s->big_ref == s->big_goal &&
        fabsf(cmd.yaw - m.big) <= YP_CENTER_WINDOW && fabsf(m.small) <= YP_CENTER_WINDOW)
        s->recenter = 0;

    const float move_dt = mode == YP_VISION ? dt * YawPitchClamp(s->command_weight, 0, 1) : dt;
    /* 手动和视觉都只前馈已限速的总角速度，回中时保留大轴陀螺补偿。 */
    const float yaw_step = YawPitchClamp(cmd.yaw - s->yaw_ref, -YP_YAW_RATE * move_dt, YP_YAW_RATE * move_dt);
    const float pitch_goal = YawPitchClamp(cmd.pitch, -YP_PITCH_RANGE, YP_PITCH_RANGE);
    /* From a mechanical stop, approach the working range more slowly. Clamp
     * here because the goal has already been projected onto the soft limit. */
    const float pitch_limit = fabsf(s->pitch_ref) > YP_PITCH_RANGE ? YP_PITCH_RECOVERY_RATE : YP_PITCH_RATE;
    const float pitch_step = YawPitchClamp(pitch_goal - s->pitch_ref, -pitch_limit * move_dt, pitch_limit * move_dt);
    s->yaw_ref += yaw_step;
    s->pitch_ref += pitch_step;
    const float alpha = dt / (YP_TRACK_FILTER_S + dt);
    if (mode == YP_VISION || mode == YP_MANUAL) {
        s->yaw_track_rate += alpha * (YP_TRACK_VELOCITY_FF * yaw_step / dt - s->yaw_track_rate);
    } else {
        s->yaw_track_rate = slew(s->yaw_track_rate, 0.0f, YP_FF_ACCEL * dt);
    }
    if (mode == YP_VISION || (s->manual_pitch && mode != YP_HOME)) {
        /* Use the actual step after soft-stop braking, in output coordinates. */
        const float gain = mode == YP_VISION ? YP_TRACK_VELOCITY_FF : YP_MANUAL_PITCH_FF;
        const float pitch_rate = gain * pitch_step / dt;
        s->pitch_track_rate += YawPitchClamp(alpha * (pitch_rate - s->pitch_track_rate),
                                            -YP_PITCH_FF_ACCEL * dt, YP_PITCH_FF_ACCEL * dt);
    } else {
        s->pitch_track_rate = slew(s->pitch_track_rate, 0.0f, YP_PITCH_FF_ACCEL * dt);
    }
    const float relative = s->yaw_ref - m.big;
    s->small_ref = YawPitchClamp(relative, -YP_SMALL_RANGE, YP_SMALL_RANGE);
    small_feedforward(s, relative, m, mode, dt);
    return 1;
}
