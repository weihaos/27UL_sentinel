#include "remote_control.h"
#include "bsp_usart.h"
#include <string.h>

#define DT7_FRAME_SIZE 18u
#define RC_TIMEOUT_MS 100u
#define RC_PARTIAL_GAP_MS 5u

static RC_ctrl_t rc_ctrl[2];
static USARTInstance *rc_usart_instance;
static USARTRxQueue rc_queue;
static uint32_t last_frame_ms, partial_ms;
static uint8_t have_frame, interrupted, partial[DT7_FRAME_SIZE], used;

static uint8_t ValidAxis(int16_t axis)
{
    return axis >= -660 && axis <= 660;
}

// 整帧检查通过后才发布，坏帧不能改变拨杆、按键边沿或有效时间。
static uint8_t DecodeDT7(const uint8_t *sbus_buf)
{
    RC_ctrl_t next = rc_ctrl[LAST];
    next.rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    next.rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    next.rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    next.rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    next.rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    next.rc.switch_right = (sbus_buf[5] >> 4) & 3u;
    next.rc.switch_left = (sbus_buf[5] >> 6) & 3u;
    if (!next.rc.switch_left || !next.rc.switch_right ||
        !ValidAxis(next.rc.rocker_r_) || !ValidAxis(next.rc.rocker_r1) ||
        !ValidAxis(next.rc.rocker_l_) || !ValidAxis(next.rc.rocker_l1) ||
        !ValidAxis(next.rc.dial) || sbus_buf[12] > 1 || sbus_buf[13] > 1)
        return 0;

    // 鼠标解析
    next.mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    next.mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    next.mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    next.mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    next.key[KEY_PRESS].keys = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (next.key[KEY_PRESS].ctrl) // ctrl键按下
        next.key[KEY_PRESS_WITH_CTRL] = next.key[KEY_PRESS];
    else
        memset(&next.key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (next.key[KEY_PRESS].shift) // shift键按下
        next.key[KEY_PRESS_WITH_SHIFT] = next.key[KEY_PRESS];
    else
        memset(&next.key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = next.key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = next.key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = next.key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            next.key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            next.key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            next.key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    rc_ctrl[LAST] = next; // 最新完整帧，TEMP 只用于本次发布
    return 1;
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *handle)
{
    interrupted = have_frame = used = 0;
    memset(rc_ctrl, 0, sizeof(rc_ctrl));
    rc_usart_instance = USARTRegisterBuffered(handle, 2u * DT7_FRAME_SIZE, &rc_queue);
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline(void)
{
    return have_frame && !interrupted && (uint32_t)(HAL_GetTick() - last_frame_ms) < RC_TIMEOUT_MS;
}

uint8_t RemoteControlGetSnapshot(RC_ctrl_t *out)
{
    USARTRxChunk chunk;
    if (!out)
        return 0;

    interrupted = 0;
    // DT7 没有帧头或校验，超出连续字节时间的残包不能拼入下一次遥控刷新。
    for (unsigned n = 0; n < USART_CHUNK_COUNT; ++n)
    {
        USARTRxResult result = USARTReadChunk(&rc_queue, &chunk);
        if (result == USART_RX_EMPTY)
            break;
        if (result == USART_RX_LOST)
        {
            used = have_frame = 0;
            break;
        }
        if (used && (uint32_t)(chunk.tick_ms - partial_ms) > RC_PARTIAL_GAP_MS)
            used = 0;
        partial_ms = chunk.tick_ms;
        for (uint16_t i = 0; i < chunk.size; ++i)
        {
            partial[used++] = chunk.bytes[i];
            if (used == DT7_FRAME_SIZE)
            {
                used = 0;
                // 先核对旧时间戳。即使本轮还收到恢复帧，也要交给上层一次失联状态。
                if (have_frame && (uint32_t)(chunk.tick_ms - last_frame_ms) >= RC_TIMEOUT_MS)
                {
                    interrupted = 1;
                    memset(&rc_ctrl[LAST], 0, sizeof(rc_ctrl[LAST]));
                }
                if (DecodeDT7(partial))
                {
                    last_frame_ms = chunk.tick_ms;
                    have_frame = 1;
                }
                else
                {
                    interrupted |= have_frame;
                    have_frame = 0;
                    memset(&rc_ctrl[LAST], 0, sizeof(rc_ctrl[LAST]));
                }
            }
        }
    }
    if (!have_frame || (uint32_t)(HAL_GetTick() - last_frame_ms) >= RC_TIMEOUT_MS)
    {
        have_frame = 0;
        memset(&rc_ctrl[LAST], 0, sizeof(rc_ctrl[LAST]));
        USARTServiceInit(rc_usart_instance); // 仅在 HAL 接收空闲时重启
    }
    const uint8_t publish = have_frame && !interrupted;
    rc_ctrl[TEMP] = publish ? rc_ctrl[LAST] : (RC_ctrl_t){0};
    *out = rc_ctrl[TEMP];
    return publish;
}
