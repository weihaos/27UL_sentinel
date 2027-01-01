#pragma once
#include <stdint.h>

/* Continuous angles in rad, rates in rad/s. Positive yaw is shared by both axes. */
#define YP_RAD(deg) ((deg) * 0.017453292519943295f)
#define YP_DEG(rad) ((rad) * 57.29577951308232f)
#define YP_SMALL_RANGE YP_RAD(55.0f)
#define YP_PITCH_RANGE YP_RAD(20.0f)
#define YP_YAW_RATE YP_RAD(60.0f)
#define YP_PITCH_RATE YP_RAD(20.0f)
#define YP_PITCH_RECOVERY_RATE YP_RAD(10.0f)
#define YP_BIG_RATE YP_RAD(90.0f)
#define YP_BIG_ACCEL YP_RAD(240.0f)
/* 60°/s 连续转向，大轴从静止加速到同速时小轴还需约 7.5°。
 * 在 40° 接力，距 55° 软限位留 15° 给加速和跟踪滞后。 */
#define YP_HANDOFF_TRIGGER YP_RAD(40.0f)
#define YP_CENTER_WINDOW YP_RAD(5.0f)
#define YP_FF_FADE_RANGE YP_RAD(5.0f)
#define YP_FF_HYSTERESIS YP_RAD(0.25f)
#define YP_FF_ACCEL YP_RAD(1800.0f)
/* Only the manual release uses this extra velocity feedback. Gains act on
 * radians and rad/s, before the existing travel and acceleration limits. */
#define YP_RECENTER_KP          22.0f
#define YP_RECENTER_KD           2.2f
#define YP_RECENTER_BAND        YP_RAD(0.10f)
#define YP_RECENTER_RATE        YP_RAD(30.0f)
#define YP_RECENTER_FILTER_S     0.008f
#define YP_RECENTER_D_TAU_S      0.040f
#define YP_RECENTER_FADE_S       0.50f
/* 总角与大轴纠偏反向时，按 60 + 120 度/秒给小轴前馈留出制动距离。 */
#define YP_BIG_SERVO_RATE YP_RAD(120.0f)
#define YP_FF_BRAKE_TIME ((YP_YAW_RATE + YP_BIG_SERVO_RATE) / YP_FF_ACCEL)
#ifndef YP_TRACK_VELOCITY_FF
#define YP_TRACK_VELOCITY_FF 1.0f
#endif
#define YP_TRACK_FILTER_S 0.025f
#define YP_MANUAL_PITCH_FF 0.8f
#define YP_PITCH_FF_ACCEL YP_RAD(600.0f)

typedef struct {
    float big, small, pitch, big_rate;
} YawPitchFeedback;

typedef struct {
    float yaw, pitch;
} YawPitchTarget;

typedef struct {
    float hold, big_goal, big_ref, big_rate;
    float yaw_ref, small_ref, small_ff, pitch_ref;
    float yaw_track_rate, pitch_track_rate; /* rad/s from the bounded reference, never raw EC deltas */
    float command_weight;  /* Slew envelope for new vision targets, never scales feedback or gravity. */
    uint8_t recenter, small_limited, manual_pitch;
    float recenter_error, recenter_slow, recenter_weight;
} YawPitchState;

typedef enum { YP_VISION, YP_MANUAL, YP_HOLD, YP_HOME, YP_RECENTER } YawPitchMode;

float YawPitchClamp(float value, float low, float high);
float YawPitchUnwrap(float wrapped, float previous);
void YawPitchReset(YawPitchState *s, YawPitchFeedback m);
void YawPitchBeginHold(YawPitchState *s, YawPitchFeedback m);
uint8_t YawPitchStep(YawPitchState *s, YawPitchFeedback m, YawPitchTarget cmd,
                     YawPitchMode mode, float dt);
