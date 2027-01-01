#pragma once

#include "dual_yaw.h"
#include <math.h>

/* All encoder calibrations are in motor degrees. Do not widen these travel limits
 * to match the simulation without measuring the output linkage and hard stops. */
#define SMALL_ZERO_DEG     118.0f
#define SMALL_STOP_DEG      60.0f
/* 两个 GM 的位置环输出单位为度/秒，速度环积分单位为电压指令格。
 * 这里只放宽内外环限幅，摇杆和视觉目标仍经过规划器限速。 */
#define SMALL_YAW_RATE_LIMIT_DPS    1000.0f
#define SMALL_YAW_SPEED_I_LIMIT_RAW 10000
#define PITCH_RATE_LIMIT_DPS        1000.0f
#define PITCH_SPEED_I_LIMIT_RAW     10000
/* 仅大 Yaw 的 MG6010 内置减速器。只换算 LK 转子速度，保留其符号。
 * IMU、单圈 ECD 和速度环目标都已按输出端给出。 */
#define MG6010_ROTOR_PER_OUTPUT 6.0f
/* MG6010 位置误差为度，速度环用 rad/s。0x280 电流指令和 GM 电压指令分开整定。 */
#define BIG_YAW_CURRENT_LIMIT_RAW 2000
#define BIG_YAW_SPEED_I_LIMIT_RAW  200
#define BIG_YAW_HOME_I_LIMIT_RAW   160
#define BIG_YAW_ANGLE_KP            7.0f
#define BIG_YAW_SPEED_KP            1.4f
#define BIG_YAW_SPEED_KI            4.0f
#define BIG_YAW_HOME_KP             1.4f
#define BIG_YAW_HOME_KI             5.4f
#define BIG_YAW_RATE_LIMIT_RAD_S YP_BIG_SERVO_RATE

/* Normal LK control only. Treat the two speeds as signed output rates.
 * The LK encoder runs opposite to world yaw on this installation. */
#define BIG_YAW_DAMP_RAW_PER_DPS    0.75f
#define BIG_YAW_DAMP_LIMIT_RAW     75.0f
#define BIG_YAW_DAMP_DC_S           0.270f
#define BIG_YAW_DAMP_LPF_S          0.012f

typedef struct {
    float mean_dps, band_dps;
    uint8_t primed;
} BigYawDamping;

static inline float BigYawDampingStep(BigYawDamping *s, float imu_rad_s, float lk_output_rad_s, float dt)
{
    /* A rigid turn on a stationary base cancels here. Reject steady base
     * rotation, then suppress high-frequency noise on the residual. */
    const float residual = YP_DEG(lk_output_rad_s + imu_rad_s);
    if (!s->primed) {
        *s = (BigYawDamping){.mean_dps = residual, .primed = 1};
        return 0.0f;
    }
    s->mean_dps += dt / (BIG_YAW_DAMP_DC_S + dt) * (residual - s->mean_dps);
    s->band_dps += dt / (BIG_YAW_DAMP_LPF_S + dt) * (residual - s->mean_dps - s->band_dps);
    /* LKMotorControl reverses the final command once, so positive LK rate
     * calls for a positive correction here and negative current on CAN. */
    return YawPitchClamp(BIG_YAW_DAMP_RAW_PER_DPS * s->band_dps,
                         -BIG_YAW_DAMP_LIMIT_RAW, BIG_YAW_DAMP_LIMIT_RAW);
}

/* 实车 GM6020，采用驱动解码后的 total_angle，抬头时编码器读数减小。
 * 三点是机械标定值。正常目标仍限制在水平 ±20°，不把机械挡块当作目标。 */
#define PITCH_ZERO_DEG     (-81.48f)  /* 水平 ECD 6338 */
#define PITCH_MOTOR_MIN   (-107.98f)  /* 抬头上限 ECD 5735 */
#define PITCH_MOTOR_MAX    (-42.01f)  /* 低头下限 ECD 7235~7236，取实测最外一格 */
#define PITCH_STOP_BAND_DEG 0.05f     /* 约一格编码器抖动，挡块处不向外补偿 */
#define PITCH_FEEDBACK_MARGIN_DEG 1.0f /* Feedback tolerance only. Never added to a reference. */
#define PITCH_MOTOR_PER_OUTPUT (-1.0f)
#define CV_TRANSITION_S      0.20f
#define PITCH_SUPPORT_RAMP_S 0.032f /* 仅冷使能渐入，松杆和换源不重启。 */
/* TX is continuous. RX resolves equivalent headings across +/-180 by default.
 * Set to 0 only for an upstream controller requesting explicit turn counts. */
#ifndef VISION_YAW_WRAPPED
#define VISION_YAW_WRAPPED 1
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
    /* 仅裁剪目标。使能时从实测角限速返回工作区，不能直接裁剪初始参考。 */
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

/* The cascade alone provides about 795 raw/deg up to the speed clamp.
 * Retain its small-signal stiffness and avoid extra RPM noise gain. */
#define PITCH_ANGLE_KP          180.0f
#define PITCH_SPEED_KP            0.100f
#define PITCH_SPEED_KI            0.65f
#define PITCH_SPEED_I_FULL_DPS  150.0f
#define PITCH_SPEED_I_FADE_DPS  440.0f

/* Electrical command units, motor degrees and seconds. The filtered speed
 * term anticipates braking only above the normal reference slew rate. */
#define PITCH_RECOVERY_RAW_PER_DEG 560.0f
#define PITCH_RECOVERY_LIMIT_RAW  3600.0f
#define PITCH_RECOVERY_BAND_DEG      0.65f
#define PITCH_RECOVERY_LEAD_S        0.120f
#define PITCH_RECOVERY_RATE_TAU_S    0.008f
#define PITCH_RECOVERY_STAGE_TAU_S   0.006f
#define PITCH_RECOVERY_OUT_TAU_S     0.008f

typedef struct {
    float rate_dps;
    float stage_raw;
    float output_raw;
} PitchRecovery;

/* Gimbal task only. Use the same motor sign for angle, speed and voltage.
 * Both dead zones are continuous. Two output poles attenuate rotor vibration
 * without filtering the original 1 kHz PI feedback. */
static inline float PitchRecoveryStep(PitchRecovery *s, float motor_deg, float ref_deg,
                                      float motor_dps, float dt)
{
    s->rate_dps += dt / (PITCH_RECOVERY_RATE_TAU_S + dt) * (motor_dps - s->rate_dps);
    const float slew = YP_DEG(YP_PITCH_RATE);
    const float excess = s->rate_dps - YawPitchClamp(s->rate_dps, -slew, slew);
    const float predicted = ref_deg - motor_deg - PITCH_RECOVERY_LEAD_S * excess;
    const float error = predicted - YawPitchClamp(predicted, -PITCH_RECOVERY_BAND_DEG,
                                                  PITCH_RECOVERY_BAND_DEG);
    const float demand = YawPitchClamp(PITCH_RECOVERY_RAW_PER_DEG * error,
                                       -PITCH_RECOVERY_LIMIT_RAW, PITCH_RECOVERY_LIMIT_RAW);
    s->stage_raw += dt / (PITCH_RECOVERY_STAGE_TAU_S + dt) * (demand - s->stage_raw);
    s->output_raw += dt / (PITCH_RECOVERY_OUT_TAU_S + dt) * (s->stage_raw - s->output_raw);

    /* Discard outward history at either stop. Always allow motion back in. */
    const float lower = motor_deg - PITCH_MOTOR_MIN - PITCH_STOP_BAND_DEG;
    const float upper = PITCH_MOTOR_MAX - motor_deg - PITCH_STOP_BAND_DEG;
    if (lower <= 0.0f) {
        s->stage_raw = fmaxf(0.0f, s->stage_raw);
        s->output_raw = fmaxf(0.0f, s->output_raw);
    } else if (upper <= 0.0f) {
        s->stage_raw = fminf(0.0f, s->stage_raw);
        s->output_raw = fminf(0.0f, s->output_raw);
    }
    return s->output_raw * YawPitchClamp(s->output_raw < 0.0f ? lower : upper, 0.0f, 1.0f);
}

/* 近水平的双向运动记录给出约 6100 格负载中心、约 1900 格半差。
 * 取较小的补偿量，余量由速度 PI 承担。单位均为 GM 电压指令格。
 * 抬头时电机角减小，重力前馈只用实测角，不从摇杆或积分反推。 */
#define PITCH_GRAVITY_LEVEL_RAW 5750.0f
#define PITCH_GRAVITY_SIN_RAW   1000.0f
#define PITCH_FRICTION_RAW      1550.0f
#define PITCH_FRICTION_DPS        10.0f
static inline float PitchGravityRaw(float motor_deg, float full_scale)
{
    const float p = YP_RAD(PitchOutputDeg(motor_deg));
    const float lift = PITCH_GRAVITY_LEVEL_RAW * cosf(p) + PITCH_GRAVITY_SIN_RAW * sinf(p);
    const float support = YawPitchClamp(lift / PITCH_MOTOR_PER_OUTPUT, -full_scale, full_scale);
    /* Keep the full inward support. Fade outward support over the last degree. */
    const float margin = support > 0 ? PITCH_MOTOR_MAX - motor_deg : motor_deg - PITCH_MOTOR_MIN;
    return support * YawPitchClamp(margin - PITCH_STOP_BAND_DEG, 0.0f, 1.0f);
}

/* The planner already filters and slew-limits this signed motor rate.
 * No sign() of noisy feedback, no kick at zero, no outward help at a limit. */
static inline float PitchFrictionRaw(float motor_deg, float motor_ff_dps)
{
    const float direction = YawPitchClamp(motor_ff_dps / PITCH_FRICTION_DPS, -1.0f, 1.0f);
    const float side = motor_ff_dps * PITCH_MOTOR_PER_OUTPUT > 0 ? 1.0f : -1.0f;
    const float remaining = YP_DEG(YP_PITCH_RANGE) - side * PitchOutputDeg(motor_deg);
    return PITCH_FRICTION_RAW * direction * YawPitchClamp(remaining / 2.0f, 0.0f, 1.0f);
}
