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
}

static void small_feedforward(YawPitchState *s, float relative, float rate, float dt)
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
    const float ff = (s->yaw_track_rate - rate) * (x * x * (3.0f - 2.0f * x));
    const float desired = YawPitchClamp(ff, -available, available);
    s->small_ff = s->small_limited ? 0.0f : slew(s->small_ff, desired, YP_FF_ACCEL * dt);
}

/* Bound this step's travel plus the stopping distance at its new speed.
 * On a reversal, brake the old velocity before accelerating in the new direction. */
static void plan_big(YawPitchState *s, float dt)
{
    const float error = s->big_goal - s->big_ref;
    const float dv = YP_BIG_ACCEL * dt;
    if (fabsf(error) <= 1.0e-6f && fabsf(s->big_rate) <= dv) {
        s->big_ref = s->hold = s->big_goal;
        s->big_rate = 0.0f;
        return;
    }

    const float braking = sqrtf(dv * dv + 2.0f * YP_BIG_ACCEL * fabsf(error)) - dv;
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

    if (mode == YP_VISION) {
        const float demand = cmd.yaw - s->hold;
        /* Allocate the final target immediately, before slewing the total heading. */
        s->recenter = 0;
        s->big_goal = s->hold + (demand - YawPitchClamp(demand, -YP_SMALL_RANGE, YP_SMALL_RANGE));
    } else if (mode == YP_MANUAL) {
        const float demand = cmd.yaw - m.big;
        if ((m.small >= YP_HANDOFF_TRIGGER && demand > YP_SMALL_RANGE) ||
            (m.small <= -YP_HANDOFF_TRIGGER && demand < -YP_SMALL_RANGE))
            s->recenter = 1;
        s->big_goal = s->recenter ? cmd.yaw : s->hold;
    } else if (mode == YP_HOLD) {
        s->big_goal = s->hold;
        s->recenter = 0;
    } else {
        return 0;
    }
    plan_big(s, dt);
    if (s->recenter && s->big_rate == 0.0f && s->big_ref == s->big_goal &&
        fabsf(cmd.yaw - m.big) <= YP_CENTER_WINDOW && fabsf(m.small) <= YP_CENTER_WINDOW)
        s->recenter = 0;

    const float move_dt = mode == YP_VISION ? dt * YawPitchClamp(s->command_weight, 0, 1) : dt;
    /* 视觉只前馈已限速的参考速度。退出跟踪时按有限斜率卸掉该项，保留大轴陀螺补偿。 */
    const float yaw_step = YawPitchClamp(cmd.yaw - s->yaw_ref, -YP_YAW_RATE * move_dt, YP_YAW_RATE * move_dt);
    const float pitch_goal = YawPitchClamp(cmd.pitch, -YP_PITCH_RANGE, YP_PITCH_RANGE);
    const float pitch_step = YawPitchClamp(pitch_goal - s->pitch_ref, -YP_PITCH_RATE * move_dt, YP_PITCH_RATE * move_dt);
    s->yaw_ref += yaw_step;
    s->pitch_ref += pitch_step;
    if (mode == YP_VISION) {
        const float alpha = dt / (YP_TRACK_FILTER_S + dt);
        s->yaw_track_rate += alpha * (YP_TRACK_VELOCITY_FF * yaw_step / dt - s->yaw_track_rate);
        const float pitch_rate = YP_TRACK_VELOCITY_FF * pitch_step / dt;
        s->pitch_track_rate += YawPitchClamp(alpha * (pitch_rate - s->pitch_track_rate),
                                            -YP_PITCH_FF_ACCEL * dt, YP_PITCH_FF_ACCEL * dt);
    } else {
        s->yaw_track_rate = slew(s->yaw_track_rate, 0.0f, YP_FF_ACCEL * dt);
        s->pitch_track_rate = slew(s->pitch_track_rate, 0.0f, YP_PITCH_FF_ACCEL * dt);
    }
    const float relative = s->yaw_ref - m.big;
    s->small_ref = YawPitchClamp(relative, -YP_SMALL_RANGE, YP_SMALL_RANGE);
    small_feedforward(s, relative, m.big_rate, dt);
    return 1;
}
