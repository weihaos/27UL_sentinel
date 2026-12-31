#pragma once
#include <stdint.h>

/* Continuous angles in rad, rates in rad/s. Positive yaw is shared by both axes. */
#define YP_RAD(deg) ((deg) * 0.017453292519943295f)
#define YP_DEG(rad) ((rad) * 57.29577951308232f)
#define YP_SMALL_RANGE YP_RAD(55.0f)
#define YP_PITCH_RANGE YP_RAD(20.0f)
#define YP_YAW_RATE YP_RAD(60.0f)
#define YP_PITCH_RATE YP_RAD(20.0f)
#define YP_BIG_RATE YP_RAD(45.0f)
#define YP_BIG_ACCEL YP_RAD(90.0f)
#define YP_HANDOFF_TRIGGER YP_RAD(50.0f)
#define YP_CENTER_WINDOW YP_RAD(5.0f)
#define YP_FF_FADE_RANGE YP_RAD(5.0f)
#define YP_FF_HYSTERESIS YP_RAD(0.25f)
#define YP_FF_ACCEL YP_RAD(1800.0f)
/* Reserve enough distance for the slew limiter at relative closing rates up to
 * 150 deg/s, including a 60 deg/s reference opposed by a 90 deg/s base. */
#define YP_FF_BRAKE_TIME (YP_RAD(150.0f) / YP_FF_ACCEL)
#ifndef YP_TRACK_VELOCITY_FF
#define YP_TRACK_VELOCITY_FF 1.0f
#endif
#define YP_TRACK_FILTER_S 0.025f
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
    uint8_t recenter, small_limited;
} YawPitchState;

typedef enum { YP_VISION, YP_MANUAL, YP_HOLD } YawPitchMode;

float YawPitchClamp(float value, float low, float high);
float YawPitchUnwrap(float wrapped, float previous);
void YawPitchReset(YawPitchState *s, YawPitchFeedback m);
void YawPitchBeginHold(YawPitchState *s, YawPitchFeedback m);
uint8_t YawPitchStep(YawPitchState *s, YawPitchFeedback m, YawPitchTarget cmd,
                     YawPitchMode mode, float dt);
