#ifndef __SEASKY_PROTOCOL_H
#define __SEASKY_PROTOCOL_H

#include <stdio.h>
#include <stdint.h>

// 本车串口固定 16 字节，小端 float32。帧中没有 CRC 或长度字段。
#define PROTOCOL_CMD_ID 0xffu
#define PROTOCOL_CMD_ID_SEND 0x78u
#define VISION_AIM_ID 0xecu
#define VISION_NAV_ID 0xedu
#define VISION_FRAME_SIZE 16u

void get_protocol_send_data(uint8_t *tx_data, uint8_t Data_length,
                            uint8_t *tx_buf, uint16_t *tx_buf_len);

uint16_t get_protocol_info_len(const uint8_t *rx_buf, uint16_t length, uint8_t *rx_data);
// 兼容旧接口，要求调用者已持有一个完整的 16 字节帧。
uint16_t get_protocol_info(uint8_t *rx_buf, uint8_t *rx_data);

#endif
