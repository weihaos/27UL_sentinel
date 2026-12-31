/**
 * @file seasky_protocol.c
 * @author Liu Wei
 * @author modified by Neozng
 * @brief 湖南大学RoBoMatster串口通信协议
 * @version 0.1
 * @date 2022-11-03
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "seasky_protocol.h"
#include "master_process.h"
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && sizeof(Vision_Recv) == 14 && sizeof(Vision_Send_s) == 13,
               "Vision wire layout changed");

// 保持上位机现有格式，0x78 + 颜色、pitch、yaw、血量、比赛阶段、受击类型 + 0 + 0x88。
void get_protocol_send_data(uint8_t *tx_data, uint8_t Data_length,
                            uint8_t *tx_buf, uint16_t *tx_buf_len)
{
    if (!tx_buf_len)
        return;
    *tx_buf_len = 0;
    if (!tx_buf || !tx_data || Data_length != 2u)
        return;
    tx_buf[0] = PROTOCOL_CMD_ID_SEND;
    memcpy(tx_buf + 1, tx_data, sizeof(Vision_Send_s));
    tx_buf[14] = 0;
    tx_buf[15] = 0x88;
    *tx_buf_len = VISION_FRAME_SIZE;
}

uint16_t get_protocol_info_len(const uint8_t *rx_buf, uint16_t length, uint8_t *rx_data)
{
    if (!rx_buf || !rx_data || length != VISION_FRAME_SIZE ||
        rx_buf[0] != PROTOCOL_CMD_ID || rx_buf[15] != 0x0d)
        return 0;

    uint8_t type = rx_buf[1], mode = rx_buf[2];
    if ((type != VISION_AIM_ID && type != VISION_NAV_ID) ||
        (type == VISION_AIM_ID && mode > AUTO_AIM) ||
        (type == VISION_NAV_ID && (mode < 1u || mode > 4u)))
        return 0;

    // 直接验证 IEEE-754 指数，避免非对齐 float 访问和 fast-math 优化掉非有限值检查。
    for (unsigned offset = 3; offset <= 11; offset += 4)
    {
        uint32_t bits;
        memcpy(&bits, rx_buf + offset, sizeof(bits));
        if ((bits & 0x7f800000u) == 0x7f800000u)
            return 0;
    }
    memcpy(rx_data, rx_buf + 1, sizeof(Vision_Recv));
    return 1;
}

uint16_t get_protocol_info(uint8_t *rx_buf, uint8_t *rx_data)
{
    return get_protocol_info_len(rx_buf, VISION_FRAME_SIZE, rx_data);
}
