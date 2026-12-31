/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "robot_def.h"
#include <string.h>

#define VISION_TIMEOUT_MS 100u
#define VISION_PARTIAL_GAP_MS 10u
#define VISION_SEND_PERIOD_MS 2u // 115200 8N1 发送 16 字节至少需 1.39 ms

typedef struct
{
    uint32_t tick_ms, seq;
    uint8_t valid, interrupted;
} VisionStream;

static VisionStream aim, nav;
static USARTRxQueue rx_queue;
static uint8_t partial[VISION_FRAME_SIZE], used;
static uint32_t partial_ms;
static Vision_Recv_s latest, recv_data;
static Vision_Send_s send_data;
static uint32_t last_tx_ms;
static uint8_t sent;

#ifdef VISION_USE_UART
static USARTInstance *vision_usart_instance;
#elif defined(VISION_USE_VCP)
#include "bsp_usb.h"
extern USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t *vis_recv_buff;

static void DecodeVision(uint16_t size)
{
    for (uint16_t i = 0; i < size;)
    {
        uint16_t n = size - i;
        if (n > USART_CHUNK_MAX)
            n = USART_CHUNK_MAX;
        USARTQueueFromISR(&rx_queue, vis_recv_buff + i, n);
        i += n;
    }
}
#endif

Vision_Recv_s *VisionInit(UART_HandleTypeDef *handle)
{
    aim = nav = (VisionStream){0};
    sent = used = 0;
    latest = recv_data = (Vision_Recv_s){0};
#ifdef VISION_USE_UART
    vision_usart_instance = USARTRegisterBuffered(handle, VISION_RECV_SIZE, &rx_queue);
#elif defined(VISION_USE_VCP)
    (void)handle;
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);
#endif
    return &recv_data;
}

static void InvalidateStream(VisionStream *stream)
{
    stream->interrupted |= stream->valid;
    stream->valid = 0;
}

static uint8_t HasTarget(Fire_Mode_e mode)
{
    return mode == AUTO_AIM || mode == AUTO_FIRE ||
           (VISION_NO_FIRE_HAS_TARGET && mode == NO_FIRE);
}

static void ProcessByte(uint8_t byte, uint32_t tick_ms, uint8_t *target_interrupted)
{
    if (!used && byte != PROTOCOL_CMD_ID)
        return;
    partial[used++] = byte;
    if (used != VISION_FRAME_SIZE)
        return;

    Vision_Recv frame;
    if (!get_protocol_info_len(partial, used, (uint8_t *)&frame))
    {
        if (partial[1] == VISION_AIM_ID)
            InvalidateStream(&aim);
        if (partial[1] == VISION_NAV_ID)
            InvalidateStream(&nav);
        // 只在整帧无效时重新找帧头，float 内部也可能含有 0xff。
        unsigned skip = 1;
        while (skip < used && partial[skip] != PROTOCOL_CMD_ID)
            ++skip;
        used -= skip;
        memmove(partial, partial + skip, used);
        return;
    }

    used = 0;
    VisionStream *stream;
    if (frame.Type == VISION_AIM_ID)
    {
        const Fire_Mode_e mode = (Fire_Mode_e)frame.Work_Mode;
        // 同批的“丢目标、恢复”也要撤销旧许可，但不能把在线的 EC 报成掉线。
        if (aim.valid && HasTarget(latest.fire_mode) && !HasTarget(mode))
            *target_interrupted = 1;
        latest.fire_mode = mode;
        latest.pitch = frame.Control_1;
        latest.yaw = frame.Control_2;
        stream = &aim;
    }
    else
    {
        latest.Chassis_Mode = frame.Work_Mode;
        latest.vel_x = frame.Control_1;
        latest.vel_y = frame.Control_2;
        latest.vel_yaw = frame.Control_3;
        stream = &nav;
    }
    if (stream->valid && (uint32_t)(tick_ms - stream->tick_ms) >= VISION_TIMEOUT_MS)
        stream->interrupted = 1;
    stream->tick_ms = tick_ms;
    ++stream->seq;
    stream->valid = 1;
}

VisionStatus VisionGetControlSnapshot(Vision_Recv_s *out)
{
    // 失效和恢复可能挤在同一次取队列内。先发布一次失效，下一拍再交付已经收到的恢复帧。
    uint8_t target_interrupted = 0;
    aim.interrupted = nav.interrupted = 0;
    // 队列保存接收时刻，任务延迟和重复读取都不会刷新命令年龄。
    USARTRxChunk chunk;
    for (unsigned n = 0; n < USART_CHUNK_COUNT; ++n)
    {
        USARTRxResult result = USARTReadChunk(&rx_queue, &chunk);
        if (result == USART_RX_EMPTY)
            break;
        if (result == USART_RX_LOST)
        {
            used = aim.valid = nav.valid = 0;
            break;
        }
        if (used && (uint32_t)(chunk.tick_ms - partial_ms) > VISION_PARTIAL_GAP_MS)
            used = 0;
        partial_ms = chunk.tick_ms;
        for (uint16_t i = 0; i < chunk.size; ++i)
            ProcessByte(chunk.bytes[i], chunk.tick_ms, &target_interrupted);
    }

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - aim.tick_ms) >= VISION_TIMEOUT_MS)
        aim.valid = 0;
    if ((uint32_t)(now - nav.tick_ms) >= VISION_TIMEOUT_MS)
        nav.valid = 0;
    VisionStatus status = {
        .aim_seq = aim.seq, .nav_seq = nav.seq,
        .aim_online = aim.valid && !aim.interrupted,
        .nav_valid = nav.valid && !nav.interrupted
    };
    status.target_valid = status.aim_online && !target_interrupted && HasTarget(latest.fire_mode);
    status.fire_permitted = status.target_valid && latest.fire_mode == AUTO_FIRE;
    recv_data = latest;
    if (!status.target_valid)
    {
        recv_data.fire_mode = NO_FIRE;
        recv_data.target_state = NO_TARGET;
        recv_data.pitch = recv_data.yaw = 0;
    }
    if (!status.nav_valid)
    {
        recv_data.Chassis_Mode = 0;
        recv_data.vel_x = recv_data.vel_y = recv_data.vel_yaw = 0;
    }
#ifdef VISION_USE_UART
    if (!aim.valid && !nav.valid)
        USARTServiceInit(vision_usart_instance);
#endif
    if (out)
        *out = recv_data;
    return status;
}

void VisionGetSnapshot(Vision_Recv_s *out, uint8_t *aim_valid, uint8_t *nav_valid,
                       uint32_t *aim_seq, uint32_t *nav_seq)
{
    const VisionStatus status = VisionGetControlSnapshot(out);
    if (aim_valid)
        *aim_valid = status.target_valid;
    if (nav_valid)
        *nav_valid = status.nav_valid;
    if (aim_seq)
        *aim_seq = status.aim_seq;
    if (nav_seq)
        *nav_seq = status.nav_seq;
}

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    (void)work_mode;
    (void)bullet_speed;
    send_data.enemy_color = (uint8_t)enemy_color;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    (void)roll;
    VisionSet(send_data.enemy_color, yaw, pitch);
}

void VisionSet(uint8_t enemy_color, float yaw, float pitch)
{
    // 两轴在同一个控制周期发布，发送端只读取已提交的姿态。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    send_data.enemy_color = enemy_color;
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    __set_PRIMASK(mask);
}

void VisionSend(void)
{
    uint32_t now = HAL_GetTick();
    if (sent && (uint32_t)(now - last_tx_ms) < VISION_SEND_PERIOD_MS)
        return;
#ifdef VISION_USE_UART
    // HAL IT 持有缓冲区直至发送完成。先查状态，再写入同一缓冲。
    if (!USARTIsReady(vision_usart_instance))
        return;
    static uint8_t tx[VISION_SEND_SIZE];
#elif defined(VISION_USE_VCP)
    static uint8_t buffers[2][VISION_SEND_SIZE], next;
    uint8_t *tx = buffers[next];
#endif
    uint16_t length;
    get_protocol_send_data((uint8_t *)&send_data, 2, tx, &length);
#ifdef VISION_USE_UART
    if (!USARTTrySendIT(vision_usart_instance, tx, length))
        return;
#elif defined(VISION_USE_VCP)
    if (!hUsbDeviceHS.pClassData || CDC_Transmit_HS(tx, length) != USBD_OK)
        return;
    next ^= 1u;
#endif
    last_tx_ms = now;
    sent = 1;
}
