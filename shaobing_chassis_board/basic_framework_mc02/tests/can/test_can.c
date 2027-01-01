/* Loop back the real sender through a simulated four-slot H723 RX FIFO.
 * Only the CAN ID changes direction. Both parsers and CRC8 are production code. */
#include "can_comm.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

#define FILTER_COUNT 14u
#define TEST_BATCH 12u
#define QUEUE_SIZE 20u

FDCAN_HandleTypeDef hfdcan1 = {{FILTER_COUNT}}, hfdcan2 = {{FILTER_COUNT}}, hfdcan3 = {{FILTER_COUNT}};
static FakeDwt cycle;
FakeDwt *DWT = &cycle;
static uint32_t mask, tick, free_calls, mask_expected;
static unsigned attempts, fail_at, busy, read_fail, rx_calls, head, tail, poll_calls, deliveries, arrival;
static struct {
    FDCAN_RxHeaderTypeDef h;
    uint8_t bytes[64];
} frames[QUEUE_SIZE];
static unsigned max_fill = 4;
static CANCommInstance *channel;
static uint8_t data[64];
static unsigned rx_ms;
static unsigned channel_count;
static CANCommInstance *channels[TEST_BATCH];
#ifndef CHASSIS
static unsigned can3_slots, raced, motor_deliveries, link_deliveries;
static unsigned filter_fail;
struct FakeCan3 fake_can3;
static uint32_t motor_fifo = 99, link_fifo = 99;
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *bus, FDCAN_FilterTypeDef *filter)
{
    assert(bus == &hfdcan3 && filter->FilterIndex < FILTER_COUNT);
    if (filter_fail) return HAL_ERROR;
    if (filter->FilterID1 == CAN3_LK_RX_ID) motor_fifo = filter->FilterConfig;
    if (filter->FilterID1 == CAN3_LINK_RX_ID) link_fifo = filter->FilterConfig;
    return HAL_OK;
}
#endif

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1; }
void __set_PRIMASK(uint32_t saved)
{
    assert(mask);
    mask = saved;
}

/* Simulate 100 us per poll. Never allow the sender to mask the wait loop. */
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *bus)
{
#ifndef CHASSIS
    if (can3_slots && mask) {
        /* Single locked recheck. A preempting motor enqueue took one slot. */
        assert(bus == &hfdcan3 && can3_slots >= 2);
        if (raced) { --can3_slots; raced = 0; }
        return can3_slots;
    }
#endif
    assert(bus == &hfdcan3 && mask == mask_expected);
    DWT->CYCCNT += 48000;
    ++free_calls;
#ifndef CHASSIS
    if (can3_slots) return can3_slots;
#endif
    return !busy;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *bus, FDCAN_TxHeaderTypeDef *h,
                                                uint8_t *bytes)
{
    assert(bus == &hfdcan3 && mask == 1 && tail < QUEUE_SIZE);
    if (++attempts == fail_at)
        return HAL_ERROR;
    assert(h->Identifier == channel->can_ins->tx_id);
    assert(h->DataLength >= FDCAN_DLC_BYTES_1 && h->DataLength <= FDCAN_DLC_BYTES_8);
    frames[tail].h =
        (FDCAN_RxHeaderTypeDef){.Identifier = channel->can_ins->rx_id, .DataLength = h->DataLength};
    memcpy(frames[tail++].bytes, bytes, h->DataLength >> 16);
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *bus, uint32_t fifo)
{
    assert(bus == &hfdcan3 && fifo < 2);
    ++poll_calls;
    return tail - head <= max_fill ? tail - head : max_fill;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *bus, uint32_t fifo, FDCAN_RxHeaderTypeDef *h,
                                         uint8_t *bytes)
{
    assert(bus == &hfdcan3 && fifo < 2 && head < tail);
    if (++rx_calls == read_fail)
        return HAL_ERROR;
    *h = frames[head].h;
    /* DLC 15 makes HAL copy 64 bytes even before the caller can reject it. */
    memcpy(bytes, frames[head++].bytes, (h->DataLength >> 16) > 8 ? 64 : h->DataLength >> 16);
    if (arrival) {
        ++tail;
        arrival = 0;
    }
    ++tick;
    return HAL_OK;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *cfg)
{
    static DaemonInstance daemons[TEST_BATCH];
    DaemonInstance *d = &daemons[channel_count];
    *d = (DaemonInstance){.callback = cfg->callback, .owner_id = cfg->owner_id};
    return d;
}
void DaemonReload(DaemonInstance *d)
{
    d->temp_count = 1;
    ++deliveries;
}
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->temp_count != 0; }

#ifdef CHASSIS
static void sink(const uint8_t *p, uint32_t ms)
{
    assert(p == channel->unpacked_recv_data);
    rx_ms = ms;
}
#endif

static void reset_case(void)
{
    head = tail = busy = fail_at = read_fail = arrival = 0;
    attempts = free_calls = rx_calls = poll_calls = deliveries = 0;
    mask = mask_expected = 0;
    tick = 100;
    rx_ms = 0;
    max_fill = 4;
    assert(!channel->recv_state && !channel->cur_recv_len);
    channel->comm_daemon->temp_count = 0;
    memset(frames, 0, sizeof frames);
}

static void drain_fifo(void)
{
    unsigned count = 0;
    while (head < tail) {
        assert(++count < 25);
        if (count & 1)
            HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
        else
            HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_FULL);
    }
}

static void check_delivery(unsigned n, unsigned start)
{
    assert(deliveries == 1 && channel->update_flag && !memcmp(data, CANCommGet(channel), n));
#ifdef CHASSIS
    assert(rx_ms == start);
#else
    (void)start;
#endif
}

static void create_channel(unsigned n)
{
    assert(channel_count < TEST_BATCH);
    CANComm_Init_Config_s cfg = {
        .send_data_len = n,
        .recv_data_len = n,
        .can_config = {.can_handle = &hfdcan3, .tx_id = 0x311, .rx_id = 0x312 + channel_count},
#ifdef CHASSIS
        .on_frame = sink,
#endif
    };
    channel = CANCommInit(&cfg);
    assert(channel);
    channels[channel_count++] = channel;
    /* Put a false header in each continuation with room for both bytes. */
    for (unsigned i = 0; i < n; i++)
        data[i] = i;
    for (unsigned i = 6; i + 1 < n; i += 8) {
        data[i] = 's';
        data[i + 1] = n;
    }
}

/* Check the deployed packet sizes against fixed CRC8 fixtures as well as
 * loopback, so sender and parser cannot both change the wire format unnoticed. */
static void test_wire_format(unsigned n)
{
    reset_case();
    CANCommSend(channel, data);
    assert(frames[0].bytes[0] == 's' && frames[0].bytes[1] == n);
    for (unsigned i = 0; i + 1 < tail; ++i)
        assert(frames[i].h.DataLength == FDCAN_DLC_BYTES_8);
    if (n == 29) {
        assert(tail == 5 && frames[4].h.DataLength == FDCAN_DLC_BYTES_1);
        assert(frames[3].bytes[7] == 0xc8 && frames[4].bytes[0] == 'e');
    } else {
        assert(n == 7 && tail == 2 && frames[1].h.DataLength == FDCAN_DLC_BYTES_3);
        assert(frames[1].bytes[1] == 0xa4 && frames[1].bytes[2] == 'e');
    }
    drain_fifo();
    check_delivery(n, 101);
}

static void test_fifo(void)
{
    reset_case();
    CANCommSend(channel, data);
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_FULL);
    assert(head == 4 && poll_calls == 1 && !deliveries);
    drain_fifo();
    check_delivery(29, 101);

    reset_case();
    CANCommSend(channel, data);
    --tail;
    arrival = 1;
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(head == 4 && tail == 5 && poll_calls == 1 && !deliveries);
    drain_fifo();
    check_delivery(29, 101);

    reset_case();
    CANCommSend(channel, data);
    read_fail = 2;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(head == 1 && rx_calls == 2 && !deliveries);
    drain_fifo();
    check_delivery(29, 101);
}

static void test_assembly(void)
{
    reset_case();
    CANCommSend(channel, data);
    frames[2].bytes[0] ^= 4;
    drain_fifo();
    assert(!deliveries);

    reset_case();
    CANCommSend(channel, data);
    frames[1].h.DataLength = 1u << 16;
    drain_fifo();
    assert(!deliveries);

    reset_case();
    CANCommSend(channel, data);
    max_fill = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    tick += 49;
    drain_fifo();
    assert(!deliveries);

    reset_case();
    CANCommSend(channel, data);
    max_fill = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    channel->comm_daemon->callback(channel->comm_daemon->owner_id);
    assert(mask == 0);
    drain_fifo();
    check_delivery(29, 101);

    reset_case();
    tick = UINT32_MAX - 2;
    CANCommSend(channel, data);
    drain_fifo();
    check_delivery(29, UINT32_MAX - 1);
}

static void test_bad_frames(void)
{
    reset_case();
    CANCommSend(channel, data);
    tail = 7;
    for (unsigned i = 0; i < tail; i++)
        frames[i] = frames[0];
    frames[0].h.DataLength = 0;
    frames[1].h.DataLength = 15u << 16;
    frames[2].h.DataLength |= 1;
    frames[3].h.IdType = 1;
    frames[4].h.RxFrameType = 1;
    frames[5].h.FDFormat = 1;
    frames[6].h.Identifier = 0x7ff;
    drain_fifo();
    assert(!channel->recv_state && !deliveries);
}

static void test_sender(void)
{
    reset_case();
    busy = 1;
    DWT->CYCCNT = UINT32_MAX - 42;
    CANCommSend(channel, data);
    assert(free_calls == 10 && !attempts && !mask);

    reset_case();
    mask = mask_expected = 1;
    CANCommSend(channel, data);
    assert(mask == 1 && attempts == 5);

    reset_case();
    CANSetDLC(channel->can_ins, 9);
    assert(!CANTransmit(channel->can_ins, 1) && !attempts);

    reset_case();
    CANSetDLC(channel->can_ins, 0);
    assert(!CANTransmit(channel->can_ins, 1) && !attempts);
}

/* Fail each enqueue position. No suffix should be queued, and exactly the
 * following valid packet must be delivered with its original capture time. */
static void test_interrupted_packet(unsigned n)
{
    const unsigned fragments = (n + CAN_COMM_OFFSET_BYTES + 7) / 8;
    for (unsigned k = 1; k <= fragments; k++) {
        reset_case();
        fail_at = k;
        CANCommSend(channel, data);
        assert(tail == k - 1 && attempts == k && !mask);
        ++data[0];
        CANCommSend(channel, data);
        drain_fifo();
        check_delivery(n, 100 + k);
    }
}

#ifndef CHASSIS
static void capture_can3(CANInstance *can)
{
    if (can->rx_id == CAN3_LK_RX_ID) {
        assert(can->rx_len == 8);
        ++motor_deliveries;
    } else {
        assert(can->rx_id == CAN3_LINK_RX_ID);
        ++link_deliveries;
    }
}

static void test_can3_sharing(void)
{
    reset_case();
    CANCommInstance route = {0};
    filter_fail = 1;
    assert(!CANRegister(&(CAN_Init_Config_s){.can_handle = &hfdcan3, .rx_id = CAN3_LK_RX_ID}));
    filter_fail = 0;
    CANInstance *lk = CANRegister(&(CAN_Init_Config_s){
        .can_handle = &hfdcan3, .tx_id = CAN3_LK_TX_ID, .rx_id = CAN3_LK_RX_ID,
        .can_module_callback = capture_can3});
    CANInstance *link = CANRegister(&(CAN_Init_Config_s){
        .can_handle = &hfdcan3, .tx_id = CAN3_LINK_TX_ID, .rx_id = CAN3_LINK_RX_ID,
        .can_module_callback = capture_can3});
    assert(lk && link && motor_fifo == FDCAN_FILTER_TO_RXFIFO0 && link_fifo == FDCAN_FILTER_TO_RXFIFO1);
    assert(!CANRegister(&(CAN_Init_Config_s){.can_handle = &hfdcan3, .rx_id = 0x100u}));
    fake_can3 = (struct FakeCan3){.PSR = 0xc3u, .ECR = 0x4250f1u, .TXBRP = 0xdu, .CCCR = 1};
    const Can3ControllerState state = CAN3ReadFaultState();
    assert(state.bus_off && state.warning && !state.error_passive && state.last_error == 3);
    assert(state.tx_errors == 241 && state.rx_errors == 80 && state.error_log == 66);
    assert(state.init && state.tx_pending == 13);
    channel = &route;
    route.can_ins = link;
    can3_slots = 1;
    assert(!CANTransmit(link, 1) && !attempts && !mask);
    can3_slots = 2;
    raced = 1;
    assert(!CANTransmit(link, 1) && !attempts && !mask && !raced);
    assert(can3_diagnostics.link_queue_failures == 2);
    route.can_ins = lk;
    assert(CANTransmit(lk, 0.2f) && attempts == 1);
    assert(can3_diagnostics.lk_queued_ms == tick);
    tick = UINT32_MAX - 5;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(motor_deliveries == 1 && can3_diagnostics.lk_rx_count == 1);
    CANSetDLC(lk, 7);
    assert(CANTransmit(lk, 0.2f));
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    assert(can3_diagnostics.lk_bad_dlc == 1 && can3_diagnostics.fifo0_lost == 1);
    assert(motor_deliveries == 1);
    tick = 44;
    CANSetDLC(lk, 8);
    assert(CANTransmit(lk, 0.2f));
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(motor_deliveries == 2 && can3_diagnostics.lk_max_gap_ms == 50);
    fail_at = attempts + 1;
    assert(!CANTransmit(lk, 0.2f) && can3_diagnostics.lk_queue_failures == 1);
    assert(can3_diagnostics.lk_queue_failure_ms == tick && !mask);
    can3_slots = 2;
    route.can_ins = link;
    assert(CANTransmit(link, 1) && !mask);
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST);
    assert(link_deliveries == 1 && can3_diagnostics.fifo1_lost == 1);
    assert(can3_diagnostics.link_rx_ms == tick && can3_diagnostics.lk_rx_ms == tick - 1);
    free(lk);
    free(link);
    channel = NULL;
}
#endif

int main(int argc, char **argv)
{
    CANComm_Init_Config_s bad = {.send_data_len = CAN_COMM_MAX_BUFFSIZE + 1};
    assert(!CANCommInit(&bad));
    bad.send_data_len = 1;
    bad.recv_data_len = CAN_COMM_MAX_BUFFSIZE + 1;
    assert(!CANCommInit(&bad));

    /* A fresh process keeps each batch within the hardware filter count. */
    assert(argc == 2);
    const unsigned first = (unsigned)strtoul(argv[1], NULL, 10);
    assert(first >= 1 && first <= CAN_COMM_MAX_BUFFSIZE);
    for (unsigned n = first; n < first + TEST_BATCH && n <= CAN_COMM_MAX_BUFFSIZE; n++) {
        create_channel(n);
        if (n == 7 || n == 29)
            test_wire_format(n);
        if (n == 29) {
            test_fifo();
            test_assembly();
            test_bad_frames();
            test_sender();
        }
        test_interrupted_packet(n);
    }
#ifndef CHASSIS
    if (first == 1) test_can3_sharing();
#endif
    for (unsigned i = 0; i < channel_count; i++) {
        free(channels[i]->can_ins);
        free(channels[i]);
    }
    return 0;
}
