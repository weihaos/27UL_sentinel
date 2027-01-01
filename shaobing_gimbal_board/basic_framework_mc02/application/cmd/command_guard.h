#pragma once

#include <stdint.h>

typedef enum { CMD_STOP, CMD_MANUAL, CMD_VISION, CMD_YAW_HOME } CommandSource;

typedef struct {
    CommandSource source;
    uint8_t armed, dial_ready, shoot_enabled;
    uint8_t aim_live, nav_live;
    uint32_t blocked_aim_seq, blocked_nav_seq;
} CommandGuard;

typedef struct {
    uint8_t rc_ok, feedback_ok;
    uint8_t left, right; /* DT7: up 1, down 2, middle 3 */
    int16_t dial;
    uint8_t aim_valid, nav_valid; /* EC target permission, not merely link status */
    uint32_t aim_seq, nav_seq;
} CommandInputs;

/* STOP is a physical acknowledgement. No automatic restart from a held RUN switch. */
static inline void CommandGuardStep(CommandGuard *s, const CommandInputs *in)
{
    const uint8_t healthy = in->rc_ok && in->feedback_ok &&
                            (in->right == 2 || in->right == 3) &&
                            (in->left >= 1 && in->left <= 3);
    if (!healthy || in->left == 2 || !s->armed) {
        *s = (CommandGuard){ .armed = healthy && in->left == 2 };
        return;
    }

    const CommandSource next = in->right == 3 ? CMD_VISION : CMD_MANUAL;
    if (s->source != next) {
        *s = (CommandGuard){ .source = next, .armed = 1,
                             .blocked_aim_seq = in->aim_seq, .blocked_nav_seq = in->nav_seq };
    }
    /* 切源时屏蔽已收到的全部帧。同源中断时只屏蔽上次使用的帧，
     * 以便下一拍接收本拍因中断暂缓交付的新帧。 */
    s->aim_live = next == CMD_VISION && in->aim_valid &&
                  (s->aim_live || in->aim_seq != s->blocked_aim_seq);
    s->nav_live = next == CMD_VISION && in->nav_valid &&
                  (s->nav_live || in->nav_seq != s->blocked_nav_seq);
    if (s->aim_live) s->blocked_aim_seq = in->aim_seq;
    if (s->nav_live) s->blocked_nav_seq = in->nav_seq;

    /* Require a new dial action after a fault or a source change. */
    if (next == CMD_VISION && !s->aim_live) {
        s->shoot_enabled = s->dial_ready = 0;
    } else if (in->dial > 560) {
        s->shoot_enabled = s->dial_ready = 0;
    } else if (in->dial < -560) {
        if (s->dial_ready) s->shoot_enabled = 1;
        s->dial_ready = 0;
    } else {
        s->dial_ready = 1;
    }
}
