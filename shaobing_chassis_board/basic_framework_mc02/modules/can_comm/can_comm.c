#include "can_comm.h"
#include "memory.h"
#include "stdlib.h"
#include "crc8.h"

/* All fragments except the final one are full 8-byte classical CAN frames.
 * Payload bytes may also start with 's', length. Only resync on a broken
 * assembly, and keep the original timestamp of the next possible header. */
static void CANCommResetRx(CANCommInstance *comm)
{
    comm->recv_state = 0;
    comm->cur_recv_len = 0;
}

static void CANCommResync(CANCommInstance *comm, uint32_t now)
{
    for (size_t pos = 8; pos + 8 <= comm->cur_recv_len; pos += 8)
    {
        if (comm->raw_recvbuf[pos] != CAN_COMM_HEADER ||
            comm->raw_recvbuf[pos + 1] != comm->recv_data_len ||
            (uint32_t)(now - comm->fragment_ms[pos / 8]) >= comm->assembly_timeout_ms)
            continue;
        comm->cur_recv_len -= pos;
        memmove(comm->raw_recvbuf, comm->raw_recvbuf + pos, comm->cur_recv_len);
        memmove(comm->fragment_ms, comm->fragment_ms + pos / 8,
                (comm->cur_recv_len / 8) * sizeof(comm->fragment_ms[0]));
        return;
    }
    CANCommResetRx(comm);
}

static void CANCommRxCallback(CANInstance *can)
{
    CANCommInstance *comm = (CANCommInstance *)can->id;
    const uint32_t now = HAL_GetTick();
    const size_t n = can->rx_len;
    const size_t total = comm->recv_buf_len;
    if (!n || n > sizeof(can->rx_buff) || n > total)
    {
        CANCommResetRx(comm);
        return;
    }
    if (comm->recv_state && (comm->cur_recv_len + n > total ||
        (uint32_t)(now - comm->fragment_ms[0]) >= comm->assembly_timeout_ms))
        CANCommResync(comm, now);

    const size_t pos = comm->cur_recv_len;
    if (pos + n > total || (n < 8 && pos + n != total))
    {
        CANCommResetRx(comm);
        return;
    }
    if (!pos && (n < 2 || can->rx_buff[0] != CAN_COMM_HEADER ||
                 can->rx_buff[1] != comm->recv_data_len))
        return;

    comm->recv_state = 1;
    comm->fragment_ms[pos / 8] = now;
    memcpy(comm->raw_recvbuf + pos, can->rx_buff, n);
    comm->cur_recv_len += n;
    if (comm->cur_recv_len != total)
        return;

    const uint8_t *raw = comm->raw_recvbuf;
    if (raw[total - 1] == CAN_COMM_TAIL &&
        raw[total - 2] == crc_8(raw + 2, comm->recv_data_len))
    {
        memcpy(comm->unpacked_recv_data, raw + 2, comm->recv_data_len);
        comm->update_flag = 1;
        if (comm->on_frame)
            comm->on_frame(comm->unpacked_recv_data, comm->fragment_ms[0]);
        DaemonReload(comm->comm_daemon);
    }
    else if (n == 8)
    {
        CANCommResync(comm, now);
        return;
    }
    CANCommResetRx(comm);
}

static void CANCommLostCallback(void *cancomm)
{
    CANCommInstance *comm = (CANCommInstance *)cancomm;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    /* Do not tear down a fresh partial packet while waiting for the first
     * complete packet to reload the daemon. */
    if (!DaemonIsOnline(comm->comm_daemon) && comm->recv_state &&
        (uint32_t)(HAL_GetTick() - comm->fragment_ms[0]) >= comm->assembly_timeout_ms)
        CANCommResetRx(comm);
    __set_PRIMASK(mask);
}

CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config)
{
    if (!comm_config || comm_config->send_data_len > CAN_COMM_MAX_BUFFSIZE ||
        comm_config->recv_data_len > CAN_COMM_MAX_BUFFSIZE)
        return NULL;
    CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance));
    if (!ins)
        return NULL;
    memset(ins, 0, sizeof(CANCommInstance));

    ins->recv_data_len = comm_config->recv_data_len;
    ins->on_frame = comm_config->on_frame;
    ins->assembly_timeout_ms = comm_config->assembly_timeout_ms ? comm_config->assembly_timeout_ms : 50u;
    ins->recv_buf_len = comm_config->recv_data_len + CAN_COMM_OFFSET_BYTES; // head + datalen + crc8 + tail
    ins->send_data_len = comm_config->send_data_len;
    ins->send_buf_len = comm_config->send_data_len + CAN_COMM_OFFSET_BYTES;
    ins->raw_sendbuf[0] = CAN_COMM_HEADER;            // head,直接设置避免每次发送都要重新赋值,下面的tail同理
    ins->raw_sendbuf[1] = comm_config->send_data_len; // datalen
    ins->raw_sendbuf[comm_config->send_data_len + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL;
    // can instance的设置
    comm_config->can_config.id = ins; // CANComm的实例指针作为CANInstance的id,回调函数中会用到
    comm_config->can_config.can_module_callback = CANCommRxCallback;
    ins->can_ins = CANRegister(&comm_config->can_config);

    Daemon_Init_Config_s daemon_config = {
        .callback = CANCommLostCallback,
        .owner_id = (void *)ins,
        .reload_count = comm_config->daemon_count,
    };
    ins->comm_daemon = DaemonRegister(&daemon_config);
    return ins;
}

void CANCommSend(CANCommInstance *instance, uint8_t *data)
{
    if (!instance || !instance->can_ins || !data)
        return;
    memcpy(instance->raw_sendbuf + 2, data, instance->send_data_len);
    instance->raw_sendbuf[2 + instance->send_data_len] =
        crc_8(instance->raw_sendbuf + 2, instance->send_data_len);

    for (size_t i = 0; i < instance->send_buf_len; i += 8)
    {
        const size_t remaining = instance->send_buf_len - i;
        const uint8_t length = remaining >= 8 ? 8 : (uint8_t)remaining;
        CANSetDLC(instance->can_ins, length);
        memcpy(instance->can_ins->tx_buff, instance->raw_sendbuf + i, length);
        if (!CANTransmit(instance->can_ins, 1))
            return; /* Never queue a suffix after a failed fragment. */
    }
}

void *CANCommGet(CANCommInstance *instance)
{
    instance->update_flag = 0; // 读取后将更新flag置为0
    return instance->unpacked_recv_data;
}

uint8_t CANCommIsOnline(CANCommInstance *instance)
{
    return DaemonIsOnline(instance->comm_daemon);
}
