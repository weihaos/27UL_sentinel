#ifndef MOTOR_GUARD_H
#define MOTOR_GUARD_H

#include "motor_def.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 上板应用每 2 ms 更新一次参考值，电机任务独立检查各轴是否仍在更新。 */
#define MOTOR_REF_TIMEOUT_MS 10u

typedef struct
{
    volatile uint32_t feedback_ms;
    volatile uint32_t ref_ms;
    volatile uint8_t feedback_seen;
    volatile uint8_t feedback_loss_pending; // 仅应用采样确认，清 PID 不能吃掉断流事件。
    volatile uint8_t ref_valid;
    volatile uint8_t reset_pending;
    uint8_t running;
    uint32_t last_step_ms;
} MotorGuard;

static inline uint8_t MotorFeedbackFresh(const MotorGuard *guard, uint32_t timeout_ms)
{
    /* 先读时间戳，再读时钟，避免 CAN 接收恰好跨 tick 时无符号相减下溢。 */
    if (!guard->feedback_seen)
        return 0;
    uint32_t stamp = guard->feedback_ms;
    uint32_t now = HAL_GetTick();
    if (stamp != guard->feedback_ms) // 检查过程中收到新帧，仅重读一次。
    {
        stamp = guard->feedback_ms;
        now = HAL_GetTick();
    }
    return (uint32_t)(now - stamp) < timeout_ms;
}

static inline void MotorFeedbackReceived(MotorGuard *guard, uint32_t timeout_ms, uint8_t armed)
{
    const uint32_t now = HAL_GetTick();
    if (guard->feedback_seen && (uint32_t)(now - guard->feedback_ms) >= timeout_ms)
    {
        /* 即使整个超时窗口落在两次 GimbalSample 之间，也要让应用看到一次故障。
         * 已撤力时的第一帧只重建 PID 时间基准，无需再次触发停机。 */
        if (armed)
            guard->feedback_loss_pending = 1;
        guard->reset_pending = 1;
    }
    guard->feedback_ms = now;
    guard->feedback_seen = 1;
}

/* 调用者在同一反馈采样临界区内屏蔽 CAN 接收中断。 */
static inline uint8_t MotorConsumeFeedbackLoss(MotorGuard *guard)
{
    if (!guard->feedback_loss_pending)
        return 0;
    guard->ref_valid = 0;
    guard->feedback_loss_pending = 0;
    return 1;
}

static inline void MotorReferenceReceived(MotorGuard *guard, float ref)
{
    guard->ref_ms = HAL_GetTick();
    guard->ref_valid = isfinite(ref) != 0;
    if (!guard->ref_valid)
        guard->reset_pending = 1;
}

static inline void MotorResetPID(PIDInstance *pid)
{
    /* 与 PIDInit 一致，Measure 之前是配置，之后是积分、历史值、计时及错误计数。 */
    memset((uint8_t *)pid + offsetof(PIDInstance, Measure), 0, sizeof(*pid) - offsetof(PIDInstance, Measure));
    (void)DWT_GetDeltaT(&pid->DWT_CNT);
}

/* 只有电机任务修改 PID。停机清历史，重新使能的第一拍只重建时间基准。 */
static inline uint8_t MotorCanRun(MotorGuard *guard, uint8_t enabled,
                                 PIDInstance *angle, PIDInstance *speed, PIDInstance *current)
{
    const uint32_t ref_ms = guard->ref_ms;
    const uint32_t now = HAL_GetTick();
    if (!enabled || guard->feedback_loss_pending || !guard->ref_valid ||
        (uint32_t)(now - ref_ms) >= MOTOR_REF_TIMEOUT_MS)
    {
        guard->ref_valid = 0; // 反馈恢复后，必须有新的应用目标。
        enabled = 0;
    }
    const uint8_t reset = guard->reset_pending || enabled != guard->running ||
                          (enabled && (uint32_t)(now - guard->last_step_ms) >= MOTOR_REF_TIMEOUT_MS);
    guard->last_step_ms = now;
    if (reset)
    {
        guard->reset_pending = 0;
        guard->running = enabled;
        MotorResetPID(angle);
        MotorResetPID(speed);
        MotorResetPID(current);
        return 0;
    }
    return enabled;
}

static inline float MotorReadValue(const float *value)
{
    return value != NULL ? *value : NAN;
}

static inline float MotorClamp(float value, float limit)
{
    if (!isfinite(value) || !isfinite(limit) || limit < 0.0f)
        return NAN;
    return value > limit ? limit : (value < -limit ? -limit : value);
}

static inline float MotorPIDStep(PIDInstance *pid, float feedback, float ref)
{
    if (!isfinite(ref) || !isfinite(feedback))
        return NAN;
    return PIDCalculate(pid, feedback, ref);
}

/* 云台位置环为纯 P。取未截断的 P 值与速度前馈求和，再统一限速，避免反向前馈被重复限幅。 */
static inline float MotorSpeedTarget(PIDInstance *angle, float ref, float ff, uint8_t position_loop)
{
    if (!isfinite(ref) || !isfinite(ff))
        return NAN;
    if (!position_loop)
        return ref + ff;
    if (angle->Ki == 0.0f && angle->Kd == 0.0f && !(angle->Improve & PID_OutputFilter) &&
        fabsf(angle->Err) > angle->DeadBand)
        ref = angle->Pout;
    return MotorClamp(ref + ff, angle->MaxOut);
}

/* 云台速度 PI 输出仍是驱动协议原始量。含前馈的总输出饱和时只撤回同向新增积分。 */
static inline float MotorGimbalOutput(PIDInstance *speed, float feedback, float ref,
                                      float current_ff, float driver_limit)
{
    const float previous_i = speed->Iout;
    float out = MotorPIDStep(speed, feedback, ref);
    if (!isfinite(out) || !isfinite(current_ff))
        return NAN;
    if (speed->DeadBand == 0 && speed->Err == 0 && speed->Ki != 0)
        out = speed->Iout; // 速度恰好跟上时仍须保持已有的负载补偿。
    else if (!(speed->Improve & PID_OutputFilter) && fabsf(speed->Err) > speed->DeadBand)
        out = speed->Pout + speed->Iout + speed->Dout;
    const float request = out + current_ff;
    const float available = MotorClamp(request, fminf(speed->MaxOut, driver_limit));
    if ((speed->Iout - previous_i) * (request - available) > 0.0f)
    {
        speed->Iout = previous_i;
        speed->ITerm = speed->Last_ITerm = 0.0f;
    }
    return available;
}

typedef struct
{
    PIDInstance *angle;
    PIDInstance *speed;
    PIDInstance *current;
    const float *angle_feedback;
    const float *speed_feedback;
    const float *speed_ff;
    const float *current_ff;
    float measured_current;
    float gimbal_limit; // 非零只用于云台执行器，单位为该驱动的 CAN 原始指令。
} MotorLoop;

static inline int16_t MotorLoopStep(MotorGuard *guard, const Motor_Control_Setting_s *setting,
                                    const MotorLoop *loop, float ref, uint8_t enabled)
{
    const uint8_t gimbal = loop->gimbal_limit > 0.0f;
    if (!MotorCanRun(guard, enabled, loop->angle, loop->speed, loop->current))
        return 0;

    const uint8_t position = (setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP;
    const uint8_t speed = (setting->close_loop_type & SPEED_LOOP) &&
                          (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP));
    const float current_ff = (setting->feedforward_flag & CURRENT_FEEDFORWARD) ?
                             MotorReadValue(loop->current_ff) : 0.0f;
    if (position)
        ref = MotorPIDStep(loop->angle, MotorReadValue(loop->angle_feedback), ref);
    if (speed)
    {
        const float ff = (setting->feedforward_flag & SPEED_FEEDFORWARD) ? MotorReadValue(loop->speed_ff) : 0.0f;
        ref = MotorSpeedTarget(loop->angle, ref, ff, position);
        const float feedback = MotorReadValue(loop->speed_feedback);
        if (gimbal)
            ref = MotorGimbalOutput(loop->speed, feedback, ref, current_ff, loop->gimbal_limit);
        else
            ref = MotorPIDStep(loop->speed, feedback, ref) + current_ff;
    }
    else
        ref += current_ff;
    if (setting->close_loop_type & CURRENT_LOOP)
        ref = MotorPIDStep(loop->current, loop->measured_current, ref);
    ref = MotorClamp(ref, gimbal ? loop->gimbal_limit : 32767.0f);
    if (!isfinite(ref))
    {
        guard->reset_pending = 1;
        return 0;
    }
    return (int16_t)ref;
}

#endif
