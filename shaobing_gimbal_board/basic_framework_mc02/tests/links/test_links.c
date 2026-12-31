// Host replay of real BSP callbacks, DT7 and vision parsers using simulated DMA/IT.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "master_process.h"
#include "remote_control.h"
#include "../../application/cmd/command_guard.h"

uint32_t mock_ms, irq_mask;
UART_HandleTypeDef huart10;
static UART_HandleTypeDef rc_port, vision_port;
static unsigned checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); exit(1); } } while (0)

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *port, uint8_t *rx, uint16_t size)
{
    port->rx = rx;
    port->rx_size = size;
    port->RxState = HAL_BUSY;
    return HAL_OK;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *port, const uint8_t *tx, uint16_t size)
{
    if (port->gState != HAL_UART_STATE_READY)
        return HAL_BUSY;
    port->gState = HAL_BUSY;
    port->tx = tx; // 模拟 HAL 保留原始指针，不复制发送区
    port->tx_size = size;
    ++port->sent;
    return HAL_OK;
}

int HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, const uint8_t *tx, uint16_t size)
{
    return HAL_UART_Transmit_IT(port, tx, size);
}

static void receive(UART_HandleTypeDef *port, const uint8_t *bytes, uint16_t size)
{
    CHECK(port->RxState == HAL_BUSY && size <= port->rx_size);
    memcpy(port->rx, bytes, size);
    port->RxState = HAL_UART_STATE_READY;
    HAL_UARTEx_RxEventCallback(port, size);
}

static void remote_tests(void)
{
    uint8_t frames[36] = {0};
    // 四个 11 位通道和拨轮均为 1024。右开关下、左开关中。
    frames[1] = 4;
    frames[2] = 32;
    frames[4] = 1;
    frames[5] = 0xe8;
    frames[17] = 4;
    memcpy(frames + 18, frames, 18);
    frames[18] = 30;
    RC_ctrl_t rc;
    RemoteControlInit(&rc_port);
    CHECK(!RemoteControlGetSnapshot(&rc));
    receive(&rc_port, frames, 8);
    CHECK(!RemoteControlGetSnapshot(&rc));
    receive(&rc_port, frames + 8, 10);
    CHECK(RemoteControlGetSnapshot(&rc));
    CHECK(rc.rc.switch_left == 3 && rc.rc.switch_right == 2);
    CHECK(!rc.rc.rocker_l_ && !rc.rc.rocker_l1 && !rc.rc.rocker_r_ && !rc.rc.rocker_r1 && !rc.rc.dial);
    mock_ms = 99;
    CHECK(RemoteControlGetSnapshot(&rc));
    receive(&rc_port, frames, 7);
    mock_ms = 100;
    CHECK(!RemoteControlGetSnapshot(&rc) && !rc.rc.switch_left);
    mock_ms = 110;
    receive(&rc_port, frames, 36);
    CHECK(RemoteControlGetSnapshot(&rc) && rc.rc.rocker_r_ == 30);
    frames[5] &= 0x3f;
    receive(&rc_port, frames, 18);
    CHECK(!RemoteControlGetSnapshot(&rc));
    frames[5] = 0xe8;
    frames[1] = 0;
    receive(&rc_port, frames, 18);
    CHECK(!RemoteControlGetSnapshot(&rc));
    mock_ms = UINT32_MAX - 10;
    receive(&rc_port, frames + 18, 18);
    mock_ms = 88;
    CHECK(RemoteControlGetSnapshot(&rc));
    mock_ms = 89;
    CHECK(!RemoteControlGetSnapshot(&rc));
    receive(&rc_port, frames + 18, 18);
    mock_ms += 120;
    CHECK(!RemoteControlGetSnapshot(&rc)); // 不能用解析时间给积压帧续期

    // 未经空轮询直接收到新帧，100 ms 间隙也必须使 CommandGuard 撤销使能。
    receive(&rc_port, frames + 18, 18);
    CHECK(RemoteControlGetSnapshot(&rc));
    CommandGuard guard = {.armed = 1, .source = CMD_MANUAL, .shoot_enabled = 1};
    CommandInputs input = {.feedback_ok = 1};
    mock_ms += 100;
    receive(&rc_port, frames + 18, 18);
    input.rc_ok = RemoteControlGetSnapshot(&rc);
    CHECK(!input.rc_ok && !RemoteControlIsOnline() && !rc.rc.switch_left);
    input.left = rc.rc.switch_left;
    input.right = rc.rc.switch_right;
    CommandGuardStep(&guard, &input);
    CHECK(!guard.armed && !guard.shoot_enabled && guard.source == CMD_STOP);
    input.rc_ok = RemoteControlGetSnapshot(&rc);
    CHECK(input.rc_ok && RemoteControlIsOnline() && rc.rc.rocker_r_ == 30);
    input.left = rc.rc.switch_left;
    input.right = rc.rc.switch_right;
    CommandGuardStep(&guard, &input);
    CHECK(!guard.armed && guard.source == CMD_STOP); // RUN 维持不自动重启

    // 前 18 字节坏，后 18 字节正常。同一轮 DMA 收到时也必须报告一次失效。
    receive(&rc_port, frames, 36);
    CHECK(!RemoteControlGetSnapshot(&rc) && !rc.rc.switch_left);
    CHECK(RemoteControlGetSnapshot(&rc) && rc.rc.rocker_r_ == 30);
    receive(&rc_port, frames, 18);
    receive(&rc_port, frames + 18, 18);
    CHECK(!RemoteControlGetSnapshot(&rc));
    CHECK(RemoteControlGetSnapshot(&rc) && rc.rc.rocker_r_ == 30);
    mock_ms += 99;
    receive(&rc_port, frames + 18, 18);
    CHECK(RemoteControlGetSnapshot(&rc));
    mock_ms += 100;
    CHECK(!RemoteControlGetSnapshot(&rc));
    receive(&rc_port, frames + 18, 18);
    CHECK(RemoteControlGetSnapshot(&rc)); // 已报告掉线，无需再锁一拍
}

static Vision_Recv_s v;
static uint8_t aim_ok, nav_ok;
static uint32_t aim_seq, nav_seq;

static VisionStatus snapshot(void)
{
    const VisionStatus status = VisionGetControlSnapshot(&v);
    aim_ok = status.target_valid;
    nav_ok = status.nav_valid;
    aim_seq = status.aim_seq;
    nav_seq = status.nav_seq;
    CHECK(irq_mask == 0);
    return status;
}

static void vision_guard_step(CommandGuard *guard)
{
    const CommandInputs input = {.rc_ok = 1, .feedback_ok = 1, .left = 3, .right = 3,
                                 .dial = -660, .aim_valid = aim_ok, .nav_valid = nav_ok,
                                 .aim_seq = aim_seq, .nav_seq = nav_seq};
    CommandGuardStep(guard, &input);
}

static void gap_tests(const uint8_t *frames)
{
    CommandGuard guard = {.source = CMD_VISION, .armed = 1, .shoot_enabled = 1};
    vision_guard_step(&guard);
    CHECK(guard.aim_live && guard.nav_live && guard.shoot_enabled);

    // EC 跨 100 ms，ED 保持正常。恢复帧只推迟一拍，不能被 blocked_aim_seq 再吞掉。
    mock_ms += 50;
    receive(&vision_port, frames + 16, 16);
    snapshot();
    const uint32_t a = aim_seq, n = nav_seq;
    mock_ms += 50;
    receive(&vision_port, frames, 32);
    snapshot();
    vision_guard_step(&guard);
    CHECK(!guard.aim_live && guard.nav_live && !guard.shoot_enabled);
    CHECK(!v.yaw && v.fire_mode == NO_FIRE && aim_seq == a + 1 && nav_seq == n + 1);
    snapshot();
    vision_guard_step(&guard);
    CHECK(guard.aim_live && guard.nav_live && !guard.shoot_enabled);
    CHECK(v.yaw == 23.25f && aim_seq == a + 1 && nav_seq == n + 1);

    // ED 跨 100 ms，EC 正常。导航失效不能清掉姿态。
    mock_ms += 50;
    receive(&vision_port, frames, 16);
    snapshot();
    mock_ms += 50;
    receive(&vision_port, frames, 32);
    snapshot();
    vision_guard_step(&guard);
    CHECK(guard.aim_live && !guard.nav_live && v.yaw == 23.25f && !v.vel_x);
    CHECK(aim_seq == a + 3 && nav_seq == n + 2);
    snapshot();
    vision_guard_step(&guard);
    CHECK(guard.nav_live && v.vel_x == 1.5f && nav_seq == n + 2);

    uint8_t pair[32];
    memcpy(pair, frames, 16);
    pair[2] = 9;
    memcpy(pair + 16, frames, 16);
    receive(&vision_port, pair, 32); // EC 无效帧与有效帧粘包
    snapshot();
    CHECK(!aim_ok && nav_ok && !v.yaw && aim_seq == a + 4);
    snapshot();
    CHECK(aim_ok && nav_ok && v.yaw == 23.25f && aim_seq == a + 4);
    memcpy(pair, frames + 16, 16);
    pair[15] = 0;
    receive(&vision_port, pair, 16);
    receive(&vision_port, frames + 16, 16); // ED 连续两次 DMA，一次取队列
    snapshot();
    CHECK(aim_ok && !nav_ok && !v.vel_x && nav_seq == n + 3);
    snapshot();
    CHECK(aim_ok && nav_ok && v.vel_x == 1.5f && nav_seq == n + 3);

    // 已经在较早快照报告失效时，新有效帧立即交付。
    receive(&vision_port, pair, 16);
    snapshot();
    CHECK(aim_ok && !nav_ok);
    receive(&vision_port, frames + 16, 16);
    snapshot();
    CHECK(aim_ok && nav_ok && nav_seq == n + 4);
    mock_ms += 100;
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    mock_ms = UINT32_MAX - 10;
    receive(&vision_port, frames, 32);
    snapshot();
    CHECK(aim_ok && nav_ok);
    mock_ms = 89;
    receive(&vision_port, frames, 32);
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    snapshot();
    CHECK(aim_ok && nav_ok);
}

// 切入视觉当拍已入队的恢复帧，下一拍即便恢复有效也不能用于接管。
static void switch_recovery_tests(const uint8_t *frames)
{
    for (unsigned corrupt = 0; corrupt <= 1; ++corrupt) {
        CommandGuard guard = {.source = CMD_MANUAL, .armed = 1, .shoot_enabled = 1};
        const uint32_t a = aim_seq, n = nav_seq;
        if (corrupt) {
            uint8_t bad[32];
            memcpy(bad, frames, sizeof(bad));
            bad[2] = 9;
            bad[31] = 0;
            receive(&vision_port, bad, sizeof(bad));
        } else {
            mock_ms += 100; // EC 和 ED 均恰好到期
        }
        receive(&vision_port, frames, 32);
        VisionStatus s = snapshot();
        vision_guard_step(&guard);
        CHECK(!s.aim_online && !s.fire_permitted && !nav_ok && !aim_ok);
        CHECK(aim_seq == a + 1 && nav_seq == n + 1);
        CHECK(guard.source == CMD_VISION && !guard.aim_live && !guard.nav_live && !guard.shoot_enabled);
        s = snapshot();
        vision_guard_step(&guard);
        CHECK(s.aim_online && s.fire_permitted && aim_ok && nav_ok);
        CHECK(!guard.aim_live && !guard.nav_live && !guard.shoot_enabled);
        receive(&vision_port, frames, 16);
        snapshot();
        vision_guard_step(&guard);
        CHECK(guard.aim_live && !guard.nav_live && !guard.shoot_enabled);
        receive(&vision_port, frames + 16, 16);
        snapshot();
        vision_guard_step(&guard);
        CHECK(guard.aim_live && guard.nav_live && !guard.shoot_enabled);
    }
}

static void target_policy_tests(const uint8_t *frames)
{
    CommandGuard guard = {.source = CMD_VISION, .armed = 1, .shoot_enabled = 1};
    uint8_t pair[32] = {0xff, 0xec, AUTO_AIM, [15] = 0x0d};
    receive(&vision_port, pair, 16);
    VisionStatus s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && aim_ok && !s.fire_permitted && guard.aim_live);
    CHECK(v.pitch == 0 && v.yaw == 0 && v.fire_mode == AUTO_AIM); // 零角也是合法目标
    memcpy(pair, frames, 16);
    pair[2] = NO_FIRE;
    memcpy(pair + 16, frames, 16);
    mock_ms += 99;
    const uint32_t a = aim_seq;
    receive(&vision_port, pair, 16); // 非零角不能替代目标许可
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && !s.fire_permitted && aim_seq == a + 1 && nav_ok);
    CHECK(aim_ok == VISION_NO_FIRE_HAS_TARGET && guard.aim_live == aim_ok);
    CHECK(v.fire_mode == NO_FIRE && v.yaw == (aim_ok ? 23.25f : 0.0f));
    CHECK(guard.shoot_enabled == VISION_NO_FIRE_HAS_TARGET);

    // 旧 API 仍按同一策略报告角度有效位和实际序号。
    Vision_Recv_s old;
    uint8_t old_aim, old_nav;
    uint32_t old_a, old_n;
    VisionGetSnapshot(&old, &old_aim, &old_nav, &old_a, &old_n);
    CHECK(old_aim == aim_ok && old_nav == nav_ok && old_a == aim_seq && old_n == nav_seq);
    CHECK(old.fire_mode == NO_FIRE && old.yaw == v.yaw);
    mock_ms += 99;
    s = snapshot();
    CHECK(s.aim_online && !s.fire_permitted && !nav_ok);
    receive(&vision_port, pair, 16);
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && !s.fire_permitted && aim_ok == VISION_NO_FIRE_HAS_TARGET);
    receive(&vision_port, pair + 16, 16);
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && s.fire_permitted && guard.aim_live); // 已报告无目标，首个有效目标可接管
    CHECK(guard.shoot_enabled == VISION_NO_FIRE_HAS_TARGET);
    receive(&vision_port, pair, 16);
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && !s.fire_permitted && aim_ok == VISION_NO_FIRE_HAS_TARGET);
    mock_ms += 99;
    s = snapshot();
    CHECK(s.aim_online && !s.fire_permitted);
    ++mock_ms;
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(!s.aim_online && !aim_ok && !s.fire_permitted && !guard.shoot_enabled);

    receive(&vision_port, frames, 32);
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && s.fire_permitted && guard.aim_live && guard.nav_live);
    CHECK(!guard.shoot_enabled); // 持续拨着不能自动恢复

    guard.shoot_enabled = 1;
    const uint32_t before = aim_seq;
    receive(&vision_port, pair, 32); // 同一 DMA 先 NO_FIRE 后 AUTO_FIRE
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && aim_seq == before + 2 && guard.nav_live);
    CHECK(guard.aim_live == VISION_NO_FIRE_HAS_TARGET);
    CHECK(s.fire_permitted == VISION_NO_FIRE_HAS_TARGET && guard.shoot_enabled == VISION_NO_FIRE_HAS_TARGET);
    s = snapshot();
    vision_guard_step(&guard);
    CHECK(s.aim_online && s.fire_permitted && guard.aim_live && aim_seq == before + 2);
    CHECK(guard.shoot_enabled == VISION_NO_FIRE_HAS_TARGET);
}

static void vision_tests(void)
{
    uint8_t frames[32] = {0xff, 0xec, 1, [15] = 0x0d,
                          [16] = 0xff, 0xed, 2, [31] = 0x0d};
    const float a[3] = {-5.5f, 23.25f, 0}, n[3] = {1.5f, -2.5f, 3.25f};
    memcpy(frames + 3, a, sizeof(a));
    memcpy(frames + 19, n, sizeof(n));
    mock_ms = 0;
    VisionInit(&vision_port);
    snapshot();
    CHECK(!aim_ok && !nav_ok && !aim_seq && !nav_seq);
    receive(&vision_port, frames, 7);
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    receive(&vision_port, frames + 7, 25);
    snapshot();
    CHECK(aim_ok && nav_ok && aim_seq == 1 && nav_seq == 1);
    CHECK(v.pitch == a[0] && v.yaw == a[1] && v.fire_mode == AUTO_FIRE);
    CHECK(v.Chassis_Mode == 2 && v.vel_x == n[0] && v.vel_y == n[1] && v.vel_yaw == n[2]);
    mock_ms = 50;
    receive(&vision_port, frames, 16);
    snapshot();
    CHECK(aim_ok && nav_ok && aim_seq == 2 && nav_seq == 1);
    mock_ms = 100;
    snapshot();
    CHECK(aim_ok && !nav_ok && !v.vel_x && !v.Chassis_Mode && nav_seq == 1);
    receive(&vision_port, frames + 16, 16);
    mock_ms = 150;
    snapshot();
    CHECK(!aim_ok && nav_ok && v.fire_mode == NO_FIRE && !v.yaw && aim_seq == 2);
    receive(&vision_port, frames, 32);
    snapshot();
    CHECK(aim_ok && nav_ok && aim_seq == 3 && nav_seq == 3);

    uint8_t bad[16];
    Vision_Recv decoded;
    CHECK(!get_protocol_info_len(frames, 15, (uint8_t *)&decoded));
    CHECK(!get_protocol_info_len(NULL, 16, (uint8_t *)&decoded));
    CHECK(!get_protocol_info_len(frames, 16, NULL));
    CHECK(get_protocol_info(frames, (uint8_t *)&decoded) && decoded.Control_1 == a[0]);
    memcpy(bad, frames, 16);
    const uint32_t nan = 0x7fc00000, inf = 0x7f800000;
    memcpy(bad + 7, &nan, 4);
    receive(&vision_port, bad, 16);
    snapshot();
    CHECK(!aim_ok && nav_ok && aim_seq == 3 && v.fire_mode == NO_FIRE);
    memcpy(bad, frames + 16, 16);
    memcpy(bad + 11, &inf, 4);
    receive(&vision_port, bad, 16);
    snapshot();
    CHECK(!nav_ok && nav_seq == 3);
    memcpy(bad, frames, 16);
    bad[2] = 9;
    CHECK(!get_protocol_info(bad, (uint8_t *)&decoded));
    bad[1] = 0xee;
    bad[2] = 1;
    CHECK(!get_protocol_info(bad, (uint8_t *)&decoded));
    bad[1] = 0xed;
    bad[2] = 0;
    CHECK(!get_protocol_info(bad, (uint8_t *)&decoded));
    bad[2] = 1;
    bad[15] = 0;
    CHECK(!get_protocol_info(bad, (uint8_t *)&decoded));
    receive(&vision_port, bad, 6);
    receive(&vision_port, frames, 32); // 半帧后重新同步
    snapshot();
    CHECK(aim_ok && nav_ok && aim_seq == 4 && nav_seq == 4);
    receive(&vision_port, frames, 6);
    mock_ms += 110;
    receive(&vision_port, frames + 6, 10);
    snapshot();
    CHECK(!aim_ok && !nav_ok && aim_seq == 4);
    mock_ms = UINT32_MAX - 10;
    receive(&vision_port, frames, 32);
    mock_ms = 88;
    snapshot();
    CHECK(aim_ok && nav_ok);
    mock_ms = 89;
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    receive(&vision_port, frames, 32);
    snapshot();
    HAL_UART_ErrorCallback(&vision_port);
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    for (unsigned i = 0; i <= USART_CHUNK_COUNT; ++i)
        receive(&vision_port, frames, 32);
    snapshot();
    CHECK(!aim_ok && !nav_ok);
    receive(&vision_port, frames, 32);
    snapshot();
    CHECK(aim_ok && nav_ok);
    gap_tests(frames);
    switch_recovery_tests(frames);
    target_policy_tests(frames);
}

static void transmission_tests(void)
{
    uint8_t saved[32];
    float axes[2];
    VisionSet(1, 22.25f, -3.5f);
    VisionSend();
    CHECK(vision_port.sent == 1 && vision_port.tx_size == 16);
    CHECK(vision_port.tx[0] == 0x78 && vision_port.tx[1] == 1 && vision_port.tx[15] == 0x88);
    memcpy(axes, vision_port.tx + 2, sizeof(axes));
    CHECK(axes[0] == -3.5f && axes[1] == 22.25f);
    memcpy(saved, vision_port.tx, 16);
    VisionSet(0, -190.5f, 10);
    mock_ms += 2;
    VisionSend();
    CHECK(!memcmp(saved, vision_port.tx, 16) && vision_port.sent == 1);
    vision_port.gState = HAL_UART_STATE_READY;
    VisionSend();
    CHECK(vision_port.sent == 2);
    vision_port.gState = HAL_UART_STATE_READY;
    ++mock_ms;
    VisionSend();
    CHECK(vision_port.sent == 2);
    USART_Vofa_Justfloat_Transmit(1,2,3,4,5,6,7);
    CHECK(huart10.tx_size == 32 && huart10.tx[30] == 0x80 && huart10.tx[31] == 0x7f);
    memcpy(saved, huart10.tx, 32);
    mock_ms += 4;
    USART_Vofa_Justfloat_Transmit(2,3,4,5,6,7,8);
    CHECK(huart10.sent == 1 && !memcmp(saved, huart10.tx, 32));
    huart10.gState = HAL_UART_STATE_READY;
    USART_Vofa_Justfloat_Transmit(2,3,4,5,6,7,8);
    CHECK(huart10.sent == 2);
}

int main(void)
{
    remote_tests();
    vision_tests();
    transmission_tests();
    printf("PASS links (%u checks)\n", checks);
    return 0;
}
