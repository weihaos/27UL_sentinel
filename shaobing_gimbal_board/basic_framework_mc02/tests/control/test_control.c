/* Host-only replay. Include the application to inspect its private transition states.
 * Link the production UART parser, message center, planner, motor callbacks and PID. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../modules/imu/initial_attitude.h"
#include "../../application/cmd/robot_cmd.c"
#include "../../application/gimbal/gimbal.c"
#include "../../application/shoot/shoot.c"

#define NEAR(a,b,tol) assert(fabsf((a)-(b)) <= (tol))
uint32_t mock_ms, irq_mask;
UART_HandleTypeDef huart1, huart5, huart10;
FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
volatile Can3Diagnostics can3_diagnostics;
Can3ControllerState CAN3ReadFaultState(void)
{
    assert(!irq_mask);
    return (Can3ControllerState){.tx_pending = 3, .tx_errors = 100, .warning = 1};
}
static attitude_t imu;
static uint8_t imu_ok = 1;
static uint8_t lose_imu_before_commit;
static float sensed_small, sensed_pitch;
static uint16_t chassis_encoder = YAW_CHASSIS_ALIGN_ECD;
static int16_t lk_speed_dps;
static int16_t small_tx, pitch_tx;
static Chassis_Ctrl_Cmd_s wire;

attitude_t *INS_Init(void) { return &imu; }
uint8_t INS_YawValid(void) { return imu_ok; }
uint8_t INS_ConsumeYawLoss(void) { return 0; }
float DWT_GetTimeline_ms(void) { return (float)mock_ms; }
float DWT_GetDeltaT(uint32_t *last)
{
    uint32_t d = mock_ms - *last;
    *last = mock_ms;
    return d * 0.001f;
}

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *data, uint16_t size)
{
    u->rx = data;
    u->rx_size = size;
    u->RxState = HAL_BUSY;
    return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *u, const uint8_t *p, uint16_t size)
{
    u->tx = p;
    u->tx_size = size;
    return HAL_OK;
}
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, const uint8_t *p, uint16_t size)
{
    return HAL_UART_Transmit_IT(u, p, size);
}
static void inject(UART_HandleTypeDef *u, const uint8_t *data, uint16_t count)
{
    assert(u->RxState == HAL_BUSY && count <= u->rx_size);
    memcpy(u->rx, data, count);
    u->RxState = HAL_UART_STATE_READY;
    HAL_UARTEx_RxEventCallback(u, count);
}
static void remote(unsigned left, unsigned right, int dial)
{
    uint8_t f[18] = {[1] = 4, [2] = 32, [4] = 1, [5] = 8 | (left << 6) | (right << 4),
                     [16] = (uint8_t)(dial + 1024), [17] = (dial + 1024) >> 8};
    inject(&huart5, f, sizeof f);
}
static void manual_input(int yaw, int pitch, int lateral, int forward)
{
    uint64_t axes = (uint64_t)(yaw + 1024) | ((uint64_t)(pitch + 1024) << 11) |
                    ((uint64_t)(lateral + 1024) << 22) | ((uint64_t)(forward + 1024) << 33) |
                    ((uint64_t)2 << 44) | ((uint64_t)3 << 46);
    uint8_t frame[18] = {[17] = 4};
    for (int i = 0; i < 6; ++i) frame[i] = (uint8_t)(axes >> (8 * i));
    inject(&huart5, frame, sizeof frame);
}
static void vision(uint8_t type, uint8_t mode, float x, float y)
{
    uint8_t f[16] = {0xff, type, mode, [15] = 0x0d};
    memcpy(f+3, &x, 4);
    memcpy(f+7, &y, 4);
    inject(&huart1, f, sizeof f);
}
CANCommInstance *CANCommInit(CANComm_Init_Config_s *c)
{
    static CANCommInstance link;
    assert(c->send_data_len == 29 && c->recv_data_len == 7);
    assert(c->can_config.tx_id == 0x312 && c->can_config.rx_id == 0x311);
    return &link;
}
void CANCommSend(CANCommInstance *link, uint8_t *data)
{
    assert(link);
    memcpy(&wire, data, sizeof wire);
}
CANInstance *CANRegister(CAN_Init_Config_s *c)
{
    static CANInstance instances[6];
    static unsigned i;
    assert(i < 6);
    CANInstance *can = &instances[i++];
    can->id = c->id;
    can->can_module_callback = c->can_module_callback;
    can->rx_id = c->rx_id;
    can->can_handle = c->can_handle;
    can->txconf.Identifier = c->tx_id;
    return can;
}
uint8_t CANTransmit(CANInstance *can, float timeout)
{
    (void)timeout;
    if (guard.source == CMD_STOP) {
        for (int i = 0; i < 8; ++i) assert(can->tx_buff[i] == 0);
    }
    if (can == big_yaw_motor->motor_can_ins) {
        int16_t raw = (int16_t)(can->tx_buff[2] | ((uint16_t)can->tx_buff[3] << 8));
        assert(raw >= -2000 && raw <= 2000);
    }
    const uint8_t gm = can->txconf.Identifier == 0x1ff &&
                       (can->can_handle == &hcan1 || can->can_handle == &hcan2);
    if (gm) {
        int16_t raw = (int16_t)((uint16_t)can->tx_buff[0] << 8 | can->tx_buff[1]);
        if (can->can_handle == &hcan1) small_tx = raw;
        else pitch_tx = raw;
        assert(raw >= -25000 && raw <= 25000);
    }
    if (guard.source == CMD_YAW_HOME) {
        /* Only LK #2 and GM #1 on each of CAN1/CAN2 may receive a command. */
        uint8_t lk = can == big_yaw_motor->motor_can_ins;
        for (int i = 0; i < 8; ++i)
            if (!(lk && (i == 2 || i == 3)) && !(gm && i < 2)) assert(!can->tx_buff[i]);
    }
    return 1;
}
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c)
{
    static DaemonInstance daemons[6];
    static unsigned i;
    assert(i < 6);
    daemons[i].reload_count = c->reload_count;
    return &daemons[i++];
}
void DaemonReload(DaemonInstance *d) { d->temp_count = d->reload_count; }

static void dji_feedback_ecd(DJIMotorInstance *m, uint16_t e)
{
    CANInstance *can = m->motor_can_instance;
    can->rx_len = 8;
    can->rx_buff[0] = e >> 8;
    can->rx_buff[1] = (uint8_t)e;
    can->can_module_callback(can);
}

static void dji_feedback(DJIMotorInstance *m, float deg)
{
    dji_feedback_ecd(m, (uint16_t)lroundf((deg < 0 ? deg + 360.0f : deg) * (8192.0f/360.0f)));
}

/* An actual encoder reading bypasses the test fixture's zero-angle conversion. */
static uint16_t pitch_ecd_override;

static void tick(void)
{
    CANInstance *lk_bus = big_yaw_motor->motor_can_ins;
    lk_bus->rx_len = 8;
    lk_bus->rx_buff[0] = 0xa1;
    lk_bus->rx_buff[4] = (uint8_t)lk_speed_dps;
    lk_bus->rx_buff[5] = (uint16_t)lk_speed_dps >> 8;
    lk_bus->rx_buff[6] = (uint8_t)chassis_encoder;
    lk_bus->rx_buff[7] = chassis_encoder >> 8;
    lk_bus->can_module_callback(lk_bus);
    dji_feedback(small_yaw_motor, SMALL_ZERO_DEG + sensed_small);
    if (pitch_ecd_override) dji_feedback_ecd(pitch_motor, pitch_ecd_override);
    else dji_feedback(pitch_motor, PITCH_ZERO_DEG - sensed_pitch);
    dji_feedback(friction_l, 0);
    dji_feedback(friction_r, 0);
    dji_feedback(loader, 0);
    GimbalSample();
    RobotCMDTask();
    if (lose_imu_before_commit) imu_ok = 0;
    RobotCMDCommit(GimbalTask());
    ShootTask();
    RobotCMDSend();
    if (guard.source == CMD_YAW_HOME) {
        assert(wire.chassis_mode == CHASSIS_NO_FOLLOW && !wire.wz);
        assert(fabsf(wire.vx) <= 800 && fabsf(wire.vy) <= 800);
        assert(!guard.armed && !guard.shoot_enabled && !shoot_cmd_send.shoot_mode);
        assert(pitch_motor->stop_flag == MOTOR_ENALBED && small_yaw_motor->stop_flag == MOTOR_ENALBED);
        assert(pitch_hold_raw <= 0 && !small_ff_deg_s && !pitch_ff_deg_s);
        assert(big_yaw_motor->stop_flag == MOTOR_ENALBED && big_yaw_motor->output_limit == 2000);
        assert(big_yaw_motor->motor_settings.outer_loop_type == SPEED_LOOP && !big_ff_rad_s);
        assert(!big_yaw_damping_raw && !big_yaw_damping.primed);
        assert(fabsf(big_yaw_motor->pid_ref) <= YP_RAD(YAW_HOME_SPEED_DPS));
    }
    assert(irq_mask == 0);
    for (int i = 0; i < 2; ++i) {
        LKMotorControl();
        DJIMotorControl();
        ++mock_ms;
    }
}

static void expect_stop(void)
{
    assert(!big_yaw_damping_raw && !big_yaw_damping.primed);
    assert(!pitch_recovery_raw && !pitch_drive_ff_raw);
    assert(!pitch_recovery.rate_dps && !pitch_recovery.stage_raw && !pitch_recovery.output_raw);
    assert(guard.source == CMD_STOP && !guard.shoot_enabled);
    assert(!wire.chassis_mode && !wire.vx && !wire.vy && !wire.wz);
    assert(!shoot_cmd_send.shoot_mode && !gimbal_cmd_send.gimbal_mode);
    assert(big_yaw_motor->stop_flag == MOTOR_STOP && pitch_motor->stop_flag == MOTOR_STOP);
    assert(big_yaw_motor->motor_settings.outer_loop_type == ANGLE_LOOP);
    assert(!pitch_motor->motor_controller.speed_PID.Iout && !pitch_hold_raw);
    assert(!pitch_friction_raw && !pitch_drive_ff_raw && !pitch_ff_deg_s);
}

static void replay_pitch_stops(void)
{
    const uint16_t samples[] = {7235, 7236, 7240, 5735, 5736, 6338};
    for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        pitch_ecd_override = samples[i];
        remote(2, 2, 0);
        tick();
        expect_stop();
        assert(gimbal_feedback_data.feedback_valid && guard.armed);
        const float measured = pitch_motor->measure.total_angle;
        if (samples[i] == 6338) NEAR(PitchOutputDeg(measured), 0, 0.01f);
        remote(3, 2, 0);
        tick();
        assert(guard.source == CMD_MANUAL && gimbal_cmd_send.clear_pid);
        printf("Pitch ECD %u: motor %.5f deg, first ref %.5f deg, delta %.5f deg\n",
               (unsigned)samples[i], measured, gimbal_cmd_send.pitch, gimbal_cmd_send.pitch - measured);
        /* ECD 7240 lies 0.172 degrees outside the nominal stop but inside
         * feedback tolerance. Never publish a reference beyond that stop. */
        if (samples[i] == 7240) NEAR(gimbal_cmd_send.pitch, PITCH_MOTOR_MAX, 0.0001f);
        else NEAR(gimbal_cmd_send.pitch, measured, 10.0f * CONTROL_DT + 0.001f);
        if (samples[i] >= 7235) {
            assert(gimbal_cmd_send.pitch < measured && pitch_hold_raw < 0 && pitch_tx < 0);
        } else if (samples[i] <= 5736) {
            assert(gimbal_cmd_send.pitch > measured && pitch_hold_raw == 0 && pitch_tx >= 0);
        }
        if (samples[i] == 7235 || samples[i] == 7240 || samples[i] == 5735) {
            /* Ideal tracking only. Keep the sticks centred during the return
             * from each physical stop to the nearest working limit. */
            pitch_ecd_override = 0;
            const float direction = samples[i] == 5735 ? 1.0f : -1.0f;
            for (int n = 0; n < 1020; ++n) {
                const float prev = gimbal_cmd_send.pitch;
                sensed_pitch = PitchOutputDeg(prev);
                if (n % 10 == 0) remote(3, 2, 0);
                tick();
                assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid);
                const float step = direction * (gimbal_cmd_send.pitch - prev);
                assert(step >= -1e-5f && step <= 10.0f * CONTROL_DT + 1e-5f);
                assert(!pitch_friction_raw && !pitch_ff_deg_s);
            }
            NEAR(PitchOutputDeg(gimbal_cmd_send.pitch), direction * 20.0f, 0.001f);
        }
    }

    /* Beyond the measured stops and the feedback tolerance: drop all output.
     * A valid sample with the RUN switch held must not restart motion. */
    const uint16_t faults[] = {5700, 7270, 5712, 7259};
    for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
        pitch_ecd_override = faults[i];
        tick();
        expect_stop();
        assert(!gimbal_feedback_data.feedback_valid && !guard.armed);
        pitch_ecd_override = 6338;
        tick();
        expect_stop();
        remote(2, 2, 0);
        tick();
        remote(3, 2, 0);
        tick();
        assert(guard.source == CMD_MANUAL);
    }
    pitch_ecd_override = 0;
    sensed_pitch = 0;
    puts("PASS measured pitch: level, both stops, first reference, overtravel and STOP re-arm");
}

/* Real LK CAN slot for motor 2. The original installation inverts the sign
 * between shaft effort and the positive IMU yaw axis. */
static int16_t big_yaw_raw(void)
{
    CANInstance *can = big_yaw_motor->motor_can_ins;
    assert(can->can_handle == &hcan3 && can->txconf.Identifier == 0x280 && can->rx_id == 0x142);
    const uint8_t *b = can->tx_buff;
    assert(!b[0] && !b[1] && !b[4] && !b[5] && !b[6] && !b[7]);
    return (int16_t)((uint16_t)b[2] | ((uint16_t)b[3] << 8));
}

static void yaw_input(uint16_t ecd, unsigned left, unsigned right)
{
    chassis_encoder = ecd;
    remote(left, right, 0);
    tick();
}

static void expect_locked(void)
{
    expect_stop();
    assert(!guard.armed && !big_yaw_raw() && !wire.offset_angle);
    assert(small_yaw_motor->stop_flag == MOTOR_STOP && !big_yaw_motor->speed_PID.Iout);
}

static void start_home(uint16_t ecd)
{
    imu.Gyro[2] = 0;
    yaw_input(ecd, 2, 2);
    expect_locked();
    assert(yaw_home.phase == HOME_READY);
    yaw_input(ecd, 3, 2);
    assert(guard.source == CMD_YAW_HOME && gimbal_cmd_send.clear_pid);
    assert(yaw_home.phase == HOME_MOVING && !big_yaw_raw());
}

static void pitch_stick_ticks(int stick_value, int count)
{
    for (int i = 0; i < count; ++i) {
        if (i % 7 == 0) manual_input(0, stick_value, 0, 0);
        tick();
    }
}

/* Feed recorded ECDs and fixed zero RPM into the actual parser, PI and CAN.
 * These assertions cover control effort, not the mechanics of the loaded arm. */
static void replay_pitch_hold(void)
{
    const uint16_t aligned = YAW_CHASSIS_ALIGN_ECD;
    PIDInstance *speed = &pitch_motor->motor_controller.speed_PID;
    pitch_ecd_override = 7213;
    start_home(aligned + 600);
    pitch_stick_ticks(0, 1200);
    assert(guard.source == CMD_YAW_HOME && speed->Ref == -1000.0f);
    const int16_t home_tx = pitch_tx;
    const float held_i = speed->Iout;
    assert(held_i < -900 && held_i > -3000 && home_tx < -9500);
    yaw_input(aligned + 333, 3, 2);
    yaw_input(aligned + 135, 3, 2);
    assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid && pitch_tx == home_tx);
    pitch_ecd_override = 7196;
    yaw_input(aligned, 3, 2);
    assert(pitch_tx < home_tx && speed->Iout == held_i);
    pitch_ecd_override = 7188;
    pitch_stick_ticks(0, 2);
    NEAR(PitchOutputDeg(gimbal_cmd_send.pitch), -20, 0.001f);
    NEAR(pitch_hold_raw, -3963.75f, 0.1f);
    assert(speed->Ref == -1000.0f && speed->Iout == held_i);
    const int16_t low_tx = pitch_tx;
    NEAR(pitch_recovery_raw, -3600.0f, 0.01f);
    NEAR((float)low_tx, held_i - 1000.0f * speed->Kp - 3963.75f - 3600.0f, 1.0f);
    pitch_stick_ticks(196, 426);
    const float ref = gimbal_cmd_send.pitch;
    NEAR(ref, -66.5445f, 0.02f);
    NEAR(pitch_ff_deg_s, -4.752f, 0.005f);
    assert(speed->Ref == -1000.0f);
    NEAR(pitch_friction_raw, -736.5f, 0.2f);
    NEAR((float)pitch_tx, low_tx - 736.5f, 1.0f);
    for (int i = 0; i < 2500; ++i) {
        const float prev = pitch_ff_deg_s;
        if (i % 7 == 0) manual_input(0, 0, 0, 0);
        tick();
        NEAR(gimbal_cmd_send.pitch, ref, 0.0001f);
        NEAR(pitch_ff_deg_s, fminf(0, prev + 600.0f * CONTROL_DT), 0.0001f);
        assert(speed->Ref == -1000.0f);
        NEAR(pitch_friction_raw, pitch_ff_deg_s * 155.0f, 0.01f);
        assert(!gimbal_cmd_send.clear_pid && speed->Iout == held_i);
        if (i >= 3) assert(!pitch_ff_deg_s && !pitch_friction_raw && pitch_tx == low_tx);
    }
    printf("PASS low pitch: ECD 7188, +196 stick -> %.3f motor deg, release 5s CAN %d\n", ref, pitch_tx);
    yaw_input(aligned, 2, 2);
    expect_stop();

    /* At the target with zero speed error, retain both gravity and load integral. */
    pitch_ecd_override = 6338;
    yaw_input(aligned, 2, 2);
    yaw_input(aligned, 3, 2);
    pitch_stick_ticks(0, 10);
    speed->Iout = -500;
    pitch_stick_ticks(0, 2500);
    NEAR(speed->Ref, 0.0f, 0.0001f);
    NEAR(speed->Iout, -500.0f, 0.01f);
    NEAR(pitch_hold_raw, -5750.0f, 0.5f);
    assert(pitch_tx == -6249);
    const float level = gimbal_cmd_send.pitch;
    pitch_stick_ticks(330, 100);
    NEAR(gimbal_cmd_send.pitch, level - 2, 0.001f);
    NEAR(pitch_ff_deg_s, -8.0f, 0.01f);
    assert(speed->Ref < 0 && pitch_tx < -6249 && pitch_friction_raw < -1230);
    pitch_stick_ticks(0, 25);
    NEAR(gimbal_cmd_send.pitch, level - 2, 0.001f);
    assert(!pitch_ff_deg_s);
    pitch_stick_ticks(-330, 200);
    NEAR(gimbal_cmd_send.pitch, level + 2, 0.001f);
    NEAR(pitch_ff_deg_s, 8.0f, 0.01f);
    assert(speed->Ref > 0 && pitch_tx > -6249 && pitch_friction_raw > 1230);
    puts("PASS pitch alone: zero-error load retained 5s, both stick directions, release");

    /* Reverse pitch while yaw changes from manual control to recentering. */
    for (int i = 0; i < 100; ++i) {
        const float prev = pitch_ff_deg_s;
        manual_input(i < 20 ? 330 : 0, 660, 0, 0);
        tick();
        assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid);
        NEAR(pitch_ff_deg_s, prev, 600.0f * CONTROL_DT + 0.001f);
        assert(fabsf(pitch_ff_deg_s) <= 16.01f);
        if (i == 20) assert(plan.recenter && pitch_ff_deg_s < -8.0f);
    }
    NEAR(pitch_ff_deg_s, -16.0f, 0.03f);
    /* Switching source with nonzero manual feedforward must brake smoothly. */
    for (int i = 0; i < 15; ++i) {
        const float prev = pitch_ff_deg_s;
        const float prev_ref = gimbal_cmd_send.pitch;
        remote(3, 3, 0);
        tick();
        assert(guard.source == CMD_VISION && !guard.aim_live && !gimbal_cmd_send.clear_pid);
        NEAR(gimbal_cmd_send.pitch, prev_ref, 20.0f * CONTROL_DT + 0.001f);
        NEAR(pitch_ff_deg_s, fminf(0, prev + 600.0f * CONTROL_DT), 0.001f);
    }
    assert(!pitch_ff_deg_s);
    puts("PASS manual pitch: bounded reversal, yaw recenter and moving handoff");

    for (int sign = -1; sign <= 1; sign += 2) {
        pitch_ecd_override = 6338;
        yaw_input(aligned, 2, 2);
        yaw_input(aligned, 3, 2);
        pitch_stick_ticks(sign * 660, 700);
        const float braking_ref = gimbal_cmd_send.pitch;
        pitch_stick_ticks(0, 80);
        NEAR(gimbal_cmd_send.pitch, braking_ref, 0.0001f);
        assert(sign * speed->Iout < 0 && fabsf(speed->Iout) < 2000);
        /* Explicitly seed the worst old integral for the hard-stop clear test. */
        speed->Iout = -sign * 10000.0f;
        pitch_ecd_override = sign > 0 ? 5735 : 7236;
        pitch_stick_ticks(0, 1);
        assert(sign * pitch_tx > 0 && sign * speed->Iout >= 0);
        speed->Iout = sign * 500.0f;
        pitch_stick_ticks(0, 1);
        assert(sign * speed->Iout >= 500 && sign * pitch_tx > 0);
    }
    yaw_input(aligned, 2, 2);
    expect_stop();
    pitch_ecd_override = 0;
    puts("PASS pitch: release inside brake zone, both stops reject outward I and keep inward I");
}

#ifndef SKIP_HOME_MODEL
/* A first-order signed response to the actual LK CAN command. This tests
 * the loop and interlocks, not the vehicle inertia, friction or wiring. */
static void replay_home_motion(uint16_t ecd)
{
    start_home(ecd);
    float offset = yaw_home.offset_deg, speed = 0.0f;
    int peak = 0, rotor_peak = 0, crossed = 0;
    for (int i = 0; i < 18000 && yaw_home.phase == HOME_MOVING; ++i) {
        const int raw = big_yaw_raw();
        const float last_command = yaw_home.speed_dps;
        if (!peak && raw) assert(raw * offset < 0);
        if (raw > peak) peak = raw;
        if (-raw > peak) peak = -raw;
        speed += (-0.9f * raw - speed) * (CONTROL_DT / 0.06f);
        imu.Gyro[2] = YP_RAD(speed);
        /* Independent plant assumption: the LK reports six rotor turns per
         * output turn. Only the output moves the IMU and the ECD here. */
        lk_speed_dps = (int16_t)lroundf(-6.0f * speed);
        if (lk_speed_dps > rotor_peak) rotor_peak = lk_speed_dps;
        if (-lk_speed_dps > rotor_peak) rotor_peak = -lk_speed_dps;
        imu.YawTotalAngle += speed * CONTROL_DT;
        offset -= speed * CONTROL_DT;
        uint16_t next = (uint16_t)lroundf(YAW_CHASSIS_ALIGN_ECD + offset * (65536.0f / 360.0f));
        if (chassis_encoder > 65000 && next < 500) crossed = 1;
        chassis_encoder = next;
        if (i % 10 == 0) remote(3, 2, 0);
        tick();
        if (yaw_home.phase == HOME_MOVING) {
            assert(guard.source == CMD_YAW_HOME && !gimbal_cmd_send.clear_pid);
            NEAR(yaw_home.speed_dps, last_command, YAW_HOME_ACCEL_DPS2 * CONTROL_DT + 1e-6f);
        }
    }
    assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid);
    assert(yaw_home.phase == HOME_COMPLETE && yaw_home.fault == HOME_OK && peak);
    assert(fabsf(yaw_home.offset_deg) <= YAW_HOME_DONE_DEG);
    if (ecd == 47900 || ecd == 38800) assert(crossed);
    assert(rotor_peak > 0 && fabsf(speed) < 5.0f);
    if (ecd == 38800 || ecd == 47900) {
        assert(rotor_peak >= 400 && yaw_home.elapsed_s < 3.6f);
    }
    printf("PASS auto home: ECD %u -> %u, error %.3f deg, %.2f simulated s, peak raw %d, peak rotor %d dps\n",
           (unsigned)ecd, (unsigned)chassis_encoder, yaw_home.offset_deg, yaw_home.elapsed_s, peak, rotor_peak);
    imu.Gyro[2] = 0;
    lk_speed_dps = 0;
    for (int n = 0; n < 80; ++n) {
        if (n % 10 == 0) remote(3, 2, 0);
        tick();
        assert(guard.source == CMD_MANUAL && guard.armed && !guard.shoot_enabled);
    }
    yaw_input(chassis_encoder, 3, 3);
    assert(guard.source == CMD_VISION && !guard.aim_live);
    yaw_input(chassis_encoder, 2, 2);
    expect_stop();
    assert(guard.armed);
    yaw_input(chassis_encoder, 3, 2);
    assert(guard.source == CMD_MANUAL && gimbal_cmd_send.clear_pid);
    assert(big_yaw_motor->output_limit == 2000 && !big_yaw_raw());
    assert(big_yaw_motor->motor_settings.outer_loop_type == ANGLE_LOOP);
    assert(fabsf(wire.offset_angle) < YAW_START_WINDOW_DEG);
}
#endif

static void replay_home_faults(void)
{
    yaw_input(47900, 3, 2); /* startup with MID held */
    expect_locked();
    yaw_input(47900, 2, 3);
    yaw_input(47900, 3, 2);
    expect_locked();
    yaw_input(47900, 2, 2);
    yaw_input(47900, 1, 2);
    expect_locked();
    yaw_input(47900, 3, 2);
    expect_locked();
    start_home(47900);
    for (int i = 0; i < 30; ++i) tick();
    assert(big_yaw_raw() > 0);
    yaw_input(47900, 2, 2);
    expect_locked();
    start_home(47900);
    yaw_input(47900, 3, 3);
    expect_locked();
    assert(yaw_home.fault == HOME_CANCELLED);
    yaw_input(47900, 3, 2);
    expect_locked();
    start_home(47900);
    remote(3, 2, -660);
    tick();
    expect_locked();
    yaw_input(47900, 2, 2);
    manual_input(40, 0, 0, 0); /* keep neutral on the initial engagement */
    tick();
    expect_locked();
    assert(yaw_home.fault == HOME_CANCELLED);
    start_home(47900);
    for (int i = 0; i < 51; ++i) tick(); /* RC loss */
    expect_locked();
    assert(last_control_stop.source == CMD_YAW_HOME && !last_control_stop.rc_ok);
    yaw_input(47900, 3, 2);
    expect_locked();
    start_home(47900);
    lose_imu_before_commit = 1;
    tick();
    lose_imu_before_commit = 0;
    imu_ok = 1;
    expect_locked();
    assert(yaw_home.fault == HOME_INPUT_LOSS);
    assert(last_control_stop.commit_failed && last_control_stop.feedback_faults == GIMBAL_FAULT_IMU);
    tick();
    expect_locked();
    start_home(47900);
    can3_diagnostics.lk_rx_ms = mock_ms - LK_FEEDBACK_TIMEOUT_MS;
    can3_diagnostics.lk_queue_failures = 4;
    big_yaw_motor->guard.feedback_loss_pending = 1;
    tick();
    expect_locked();
    assert(!last_control_stop.commit_failed && last_control_stop.feedback_faults == GIMBAL_FAULT_LK);
    assert(last_can3_stop.tick_ms == last_control_stop.tick_ms);
    assert(last_can3_stop.controller.tx_pending == 3 && last_can3_stop.controller.warning);
    assert(last_can3_stop.controller.tx_errors == 100);
    assert(last_can3_stop.bus.lk_rx_ms == mock_ms - 2 - LK_FEEDBACK_TIMEOUT_MS);
    can3_diagnostics.lk_queue_failures = 5;
    assert(last_can3_stop.bus.lk_queue_failures == 4);
    tick();
    expect_locked();
    start_home(47900);
    yaw_input(47800, 3, 2);
    expect_locked();
    assert(yaw_home.fault == HOME_WRONG_WAY);
    yaw_input(47900, 2, 2);
    assert(yaw_home.phase == HOME_READY);
    imu.Gyro[2] = YP_RAD(4); /* moved between DOWN and MID, before torque was enabled */
    yaw_input(47900, 3, 2);
    expect_locked();
    assert(yaw_home.fault == HOME_CANCELLED);
    start_home(47900);
    imu.Gyro[2] = NAN;
    tick();
    expect_locked();
    assert(yaw_home.fault == HOME_INPUT_LOSS);
    start_home(47900);
    yaw_home.elapsed_s = 34.999f;
    tick();
    expect_locked();
    assert(yaw_home.fault == HOME_TIMEOUT);
    yaw_input(YAW_CHASSIS_ALIGN_ECD + 32768, 2, 2);
    yaw_input(YAW_CHASSIS_ALIGN_ECD + 32768, 3, 2);
    expect_locked();
    assert(yaw_home.fault == HOME_ENCODER);
    puts("PASS home interlocks: switches, sticks, dial, RC, IMU, LK, polarity, stationary start and timeout");
}

static void replay_mg6010_speed(void)
{
    /* Reproduce the observed speed pair using fresh CAN and IMU samples.
     * The debugger snapshots were not a continuous stream of CAN frames. */
    start_home(38800);
    imu.Gyro[2] = YP_RAD(-3.3858f);
    lk_speed_dps = 22;
    tick();
    assert(guard.source == CMD_YAW_HOME && yaw_home.fault == HOME_OK);
    assert(big_yaw_motor->measure.speed_raw_dps == 22);
    NEAR(YP_DEG(big_yaw_motor->measure.speed_rads), 19.8f, 0.001f);
    NEAR(YP_DEG(gimbal_feedback_data.big_yaw_relative_spd), 19.8f, 0.001f);
    NEAR(YP_DEG(gimbal_feedback_data.big_yaw_output_spd), 3.3f, 0.001f);
    NEAR(YP_DEG(gimbal_feedback_data.big_yaw_spd), -3.3858f, 0.001f);
    NEAR(YP_DEG(big_yaw_motor->speed_PID.Measure), -3.3858f, 0.001f);
    for (int i = 0; i < 10; ++i) tick();
    assert(guard.source == CMD_YAW_HOME);
    NEAR(YP_DEG(big_yaw_motor->measure.speed_rads), 22.0f, 0.001f);
    NEAR(YP_DEG(gimbal_fetch_data.big_yaw_output_spd), 22.0f / 6.0f, 0.001f);
    imu.Gyro[2] = 0;
    for (int sign = -1; sign <= 1; sign += 2) {
        /* The stillness gate is 3 output dps. Settle the existing LK filter. */
        lk_speed_dps = sign * 19;
        for (int i = 0; i < 6; ++i) yaw_input(38800, 2, 2);
        expect_locked();
        assert(yaw_home.phase != HOME_READY);
        lk_speed_dps = sign * 18; /* exactly 3 output dps is not stationary */
        for (int i = 0; i < 10; ++i) yaw_input(38800, 2, 2);
        expect_locked();
        assert(yaw_home.phase != HOME_READY);
        lk_speed_dps = sign * 17;
        for (int i = 0; i < 6; ++i) yaw_input(38800, 2, 2);
        assert(yaw_home.phase == HOME_READY);
        yaw_input(38800, 3, 2);
        assert(guard.source == CMD_YAW_HOME);
        /* Cross the former 18 dps threshold on both feedback channels. */
        for (int rotor = 107; rotor <= 109; ++rotor) {
            lk_speed_dps = sign * rotor;
            for (int i = 0; i < 8; ++i) tick();
            assert(guard.source == CMD_YAW_HOME && yaw_home.fault == HOME_OK);
            NEAR(YP_DEG(gimbal_fetch_data.big_yaw_output_spd), sign * rotor / 6.0f, 0.001f);
        }
        imu.Gyro[2] = YP_RAD(sign * 19.0f);
        tick();
        assert(guard.source == CMD_YAW_HOME && yaw_home.fault == HOME_OK);
        imu.Gyro[2] = 0;
        lk_speed_dps = 0;
        yaw_input(38800, 2, 2);
        expect_locked();
    }
    puts("PASS MG6010: 6:1 feedback, 3 dps startup gate, no 18 dps trip in either direction");
}

static void replay_big_yaw_damping(void)
{
    const uint16_t centered = YAW_CHASSIS_ALIGN_ECD;
    for (int sign = -1; sign <= 1; sign += 2) {
        BigYawDamping d = {0};
        for (int i = 0; i < 240; ++i) {
            const float gyro = sign * YP_RAD(i * 0.4f);
            assert(BigYawDampingStep(&d, gyro, -gyro, CONTROL_DT) == 0.0f);
        }
        float extra = 0.0f;
        for (int i = 0; i < 30; ++i)
            extra = BigYawDampingStep(&d, 0, sign * YP_RAD(240.0f), CONTROL_DT);
        NEAR(sign * extra, 75.0f, 0.001f);
        for (int i = 0; i < 1600; ++i)
            extra = BigYawDampingStep(&d, 0, sign * YP_RAD(240.0f), CONTROL_DT);
        NEAR(extra, 0.0f, 0.01f);

        /* Zero world error isolates the damping path through the real LK
         * decoder, current feedforward and the final CAN sign reversal. */
        imu.YawTotalAngle = imu.Gyro[2] = 0;
        lk_speed_dps = 0;
        for (int j = 0; j < 8; ++j) yaw_input(centered, 2, 2);
        yaw_input(centered, 3, 2);
        assert(guard.source == CMD_MANUAL && big_yaw_damping_raw == 0);
        lk_speed_dps = sign * 240;  /* output rate 40 deg/s */
        for (int i = 0; i < 20; ++i) yaw_input(centered, 3, 2);
        assert(sign * big_yaw_damping_raw > 20 && sign * big_yaw_damping_raw < 30);
        assert(big_yaw_raw() == -(int16_t)big_yaw_damping_raw);
        assert(!big_yaw_motor->speed_PID.Iout);
        yaw_input(centered, 3, 3);
        assert(!gimbal_cmd_send.clear_pid && sign * big_yaw_damping_raw > 20);
        yaw_input(centered, 2, 2);
        expect_locked();
        lk_speed_dps = 0;
        for (int j = 0; j < 8; ++j) yaw_input(centered, 2, 2);
        yaw_input(centered, 3, 2);
        assert(guard.source == CMD_MANUAL && !big_yaw_damping_raw && !big_yaw_raw());
        yaw_input(centered, 2, 2);
    }
    puts("PASS big yaw: rigid turn, DC rejection, damping polarity, cap, handoff and reset");
}

static void replay_mg6010_current_limits(void)
{
    assert(!(big_yaw_motor->speed_PID.Improve & PID_ErrorHandle));
    assert(!(big_yaw_motor->angle_PID.Improve & PID_ErrorHandle));
    assert(big_yaw_motor->speed_PID.MaxOut == 2000 && big_yaw_motor->speed_PID.IntegralLimit == 200);
    for (int sign = -1; sign <= 1; sign += 2) {
        const uint16_t ecd = sign > 0 ? 47900 : 10261;
        start_home(ecd);
        /* Fixed encoder, zero rate and fresh inputs well past the former 1 s timeout. */
        for (int i = 0; i < 800; ++i) {
            if (i % 7 == 0) remote(3, 2, 0);
            tick();
            assert(guard.source == CMD_YAW_HOME && yaw_home.fault == HOME_OK);
        }
        assert(yaw_home.elapsed_s > 1.5f && big_yaw_raw() == sign * 428);
        NEAR(yaw_home.speed_dps, -sign * 72.0f, 0.001f);
        NEAR(big_yaw_motor->speed_PID.Kp, 213.4146f, 0.001f);
        NEAR(big_yaw_motor->speed_PID.Ki, 823.1707f, 0.001f);
        NEAR(big_yaw_motor->speed_PID.Iout, -sign * 160.0f, 0.001f);
        /* Large finite feedback drives the PI into saturation without changing gains. */
        imu.Gyro[2] = YP_RAD(sign * 600.0f);
        tick();
        assert(guard.source == CMD_YAW_HOME && big_yaw_raw() == sign * 2000);
        imu.Gyro[2] = 0;
        yaw_input(ecd, 2, 2);
        expect_locked();

        yaw_input(YAW_CHASSIS_ALIGN_ECD, 2, 2);
        yaw_input(YAW_CHASSIS_ALIGN_ECD, 3, 2);
        assert(guard.source == CMD_MANUAL && !big_yaw_raw());
        assert(big_yaw_motor->output_limit == 2000);
        imu.Gyro[2] = YP_RAD(sign * 600.0f);
        tick();
        assert(guard.source == CMD_MANUAL && big_yaw_raw() == sign * 2000);
        yaw_input(YAW_CHASSIS_ALIGN_ECD, 3, 3);
        assert(guard.source == CMD_VISION && big_yaw_raw() == sign * 2000);
        imu.Gyro[2] = 0.0f;
        yaw_input(YAW_CHASSIS_ALIGN_ECD, 2, 2);
        expect_stop();
        assert(!big_yaw_raw() && !big_yaw_motor->speed_PID.Iout);
    }
    puts("PASS MG6010: fixed ECD 1.6 s, homing/manual/vision +/-2000, home integral +/-160, STOP clears PI");
}

static void home_manual_handoff(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        const unsigned aligned = YAW_CHASSIS_ALIGN_ECD;
        start_home(aligned + sign * 600);
        const float small0 = gimbal_cmd_send.small_yaw, pitch0 = gimbal_cmd_send.pitch;
        for (int i = 0; i < 25; ++i) {
            imu.YawTotalAngle += sign * 0.012f;
            imu.Gyro[2] = YP_RAD(sign * 6.0f);
            manual_input(sign * 330, sign * 330, sign * 165, sign * 330);
            tick();
            assert(guard.source == CMD_YAW_HOME && !gimbal_cmd_send.clear_pid);
            assert(wire.vx == sign * 400 && wire.vy == -sign * 200 && !wire.wz);
        }
        NEAR(gimbal_cmd_send.small_yaw, small0 - sign * 1.5f, 0.001f);
        NEAR(gimbal_cmd_send.pitch, pitch0 - sign * 0.5f, 0.001f);
        assert(sign * small_tx < 0 && pitch_tx < 0);
        assert(sign * pitch_motor->motor_controller.speed_PID.Pout < 0);
        /* Off-centre sticks must not cancel homing. Centring the right stick
         * holds the GM axes relative to the rotating base. */
        const float small = gimbal_cmd_send.small_yaw, pitch = gimbal_cmd_send.pitch;
        imu.YawTotalAngle += sign * 1.0f;
        imu.Gyro[2] = 0;
        chassis_encoder = aligned + sign * 353;
        manual_input(0, 0, 0, 330);
        tick();
        assert(guard.source == CMD_YAW_HOME && wire.vx == 400);
        NEAR(gimbal_cmd_send.small_yaw, small, 0.001f);
        NEAR(gimbal_cmd_send.pitch, pitch, 0.001f);
        big_yaw_motor->speed_PID.Iout = sign * 155.0f;
        pitch_motor->motor_controller.speed_PID.Iout = -300.0f;
        small_yaw_motor->motor_controller.speed_PID.Iout = sign * 500.0f;
        imu.YawTotalAngle += sign * 1.0f;
        chassis_encoder = aligned + sign * 150;
        tick();
        assert(yaw_home.phase == HOME_COMPLETE && guard.source == CMD_MANUAL && guard.armed);
        assert(!pitch_ff_deg_s);
        assert(wire.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW && wire.vx > 399 && !wire.wz);
        assert(!guard.shoot_enabled && !gimbal_cmd_send.clear_pid);
        assert(big_yaw_motor->motor_settings.outer_loop_type == ANGLE_LOOP);
        NEAR(big_yaw_motor->speed_PID.Kp, 213.4146f, 0.001f);
        NEAR(big_yaw_motor->speed_PID.Ki, 609.7561f, 0.001f);
        NEAR(big_yaw_motor->speed_PID.IntegralLimit, 200, 0.001f);
        NEAR(big_yaw_motor->speed_PID.Iout, 0, 0.001f);
        NEAR(gimbal_cmd_send.big_yaw, imu.YawTotalAngle, 0.001f);
        NEAR(gimbal_cmd_send.small_yaw, small, 0.001f);
        NEAR(gimbal_cmd_send.pitch, pitch, 0.001f);
        /* A held 0.5 degree error adds 90 deg/s * Ki for one 2 ms tick. */
        NEAR(pitch_motor->motor_controller.speed_PID.Iout,
             -300.0f - sign * 90.0f * 28.7061f * CONTROL_DT, 0.02f);
        NEAR(small_yaw_motor->motor_controller.speed_PID.Iout, sign * 500.0f, 10.0f);
        manual_input(-sign * 330, -sign * 330, 0, -330);
        tick();
        assert(guard.source == CMD_MANUAL && wire.vx < -399);
        assert(sign * (gimbal_cmd_send.small_yaw - small) > 0);
        assert(sign * (gimbal_cmd_send.pitch - pitch) > 0);
        yaw_input(aligned, 2, 2);
        expect_stop();
        assert(!small_tx && !pitch_tx && !big_yaw_raw());
        imu.YawTotalAngle = 0;
    }
    puts("PASS homing: four stick channels, no spin, relative GM hold, direct handoff, only LK PI cleared");
}

static void replay_yaw_start(void)
{
    const uint16_t aligned = YAW_CHASSIS_ALIGN_ECD;
    replay_home_faults();
    replay_mg6010_current_limits();
    replay_big_yaw_damping();
    replay_mg6010_speed();
    home_manual_handoff();
#ifndef SKIP_HOME_MODEL
    replay_home_motion(38800);
    replay_home_motion(47900);
    replay_home_motion(5000);
#endif
    imu.YawTotalAngle = 0;
    /* Last observed stop before the incident. A held RUN must not unlock
     * even if the shaft later passes through the alignment window. */
    yaw_input(47900, 2, 2);
    expect_locked();
    yaw_input(47900, 3, 2);
    assert(guard.source == CMD_YAW_HOME && !guard.armed && wire.chassis_mode == CHASSIS_NO_FOLLOW);
    yaw_input(aligned, 3, 2);
    expect_locked();
    assert(yaw_home.fault == HOME_ENCODER);
    yaw_input(65535, 2, 3);
    expect_locked();
    yaw_input(aligned, 3, 3);
    expect_locked();
    for (int sign = -1; sign <= 1; sign += 2) {
        /* 364 counts is just inside 2 degrees and 365 is just outside. */
        yaw_input(aligned + sign * 364, 2, 2);
        assert(guard.armed);
        yaw_input(aligned + sign * 365, 3, 2);
        expect_locked();
        yaw_input(aligned, 3, 2);
        expect_locked();
        yaw_input(aligned, 2, 2);
        assert(guard.armed);
        yaw_input(aligned + sign * 365, 1, 2);
        expect_locked();
        yaw_input(aligned, 2, 3);
        yaw_input(aligned + sign * 365, 3, 3);
        expect_locked();

        imu.YawTotalAngle = sign * 31.0f;
        yaw_input(aligned, 2, 2);
        expect_stop();
        assert(guard.armed);
        yaw_input(aligned, 3, 2);
        assert(guard.source == CMD_MANUAL && wire.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW);
        assert(!wire.offset_angle && !big_yaw_raw());
        NEAR(gimbal_cmd_send.big_yaw, imu.YawTotalAngle, 0.0001f);
        imu.Gyro[2] = YP_RAD(sign * 5.0f);
        tick();
        assert(sign * big_yaw_raw() > 0);
        imu.Gyro[2] = 0;
        imu.YawTotalAngle += sign * 2.0f;
        yaw_input(aligned + 800, 3, 2); /* allow relative travel after startup */
        assert(guard.source == CMD_MANUAL && sign * big_yaw_raw() > 0);
        imu.Gyro[2] = YP_RAD(sign * 160.0f);
        tick();
        assert(guard.source == CMD_MANUAL && gimbal_feedback_data.feedback_valid && sign * big_yaw_raw() > 0);
        imu.Gyro[2] = sign * INFINITY;
        tick();
        expect_locked();
        imu.Gyro[2] = 0;
        yaw_input(aligned, 3, 2);
        expect_locked();
    }
    imu.YawTotalAngle = 0;
    puts("PASS big yaw: unaligned start, STOP, polarity, finite high rate and invalid feedback lockout");
}

/* Feedback follows the previous reference, including a quantized GM speed.
 * This tests the control path and allocation. No inertia or plant is assumed. */
static void replay_manual_yaw(int sign, int drive_ticks)
{
    const uint16_t aligned = YAW_CHASSIS_ALIGN_ECD;
    CANInstance *gm = small_yaw_motor->motor_can_instance;
    imu.YawTotalAngle = sign * 179.0f;
    imu.Gyro[2] = sensed_small = sensed_pitch = 0;
    yaw_input(aligned, 2, 2);
    yaw_input(aligned, 3, 2);
    const float initial = plan.yaw_ref;
    float locked = initial, peak_small = 0, peak_rate = 0, engage = -1;
    int held = 0;
    for (int i = 0; i < drive_ticks + 800; ++i) {
        const YawPitchState prev = plan;
        imu.YawTotalAngle = YP_DEG(prev.big_ref);
        imu.Gyro[2] = prev.big_rate;
        const int16_t rpm = (int16_t)lroundf((YP_DEG(prev.small_ref) - sensed_small) / (6 * CONTROL_DT));
        gm->rx_buff[2] = (uint16_t)rpm >> 8;
        gm->rx_buff[3] = (uint8_t)rpm;
        sensed_small = YP_DEG(prev.small_ref);
        if (i == drive_ticks) locked = prev.yaw_ref;
        manual_input(i < drive_ticks ? -sign * 660 : 0, 0, 0, 0);
        tick();
        assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid);
        assert(fabsf(plan.big_rate - prev.big_rate) <= YP_BIG_ACCEL * CONTROL_DT + 1e-6f);
        assert(fabsf(plan.small_ff - prev.small_ff) <= YP_FF_ACCEL * CONTROL_DT + 1e-6f);
        assert(fabsf(plan.big_rate) <= YP_RAD(90) && !plan.small_limited);
        NEAR(imu.YawTotalAngle + (gimbal_cmd_send.small_yaw - SMALL_ZERO_DEG),
             YP_DEG(plan.yaw_ref), 0.0001f);
        if (i == 50) assert(!plan.big_rate && sign * plan.small_ff > YP_RAD(50));
        if (i < drive_ticks && plan.big_rate && engage < 0) engage = fabsf(sensed_small);
        if (i >= drive_ticks) {
            NEAR(plan.yaw_ref, locked, 0.000001f);
            if (fabsf(plan.big_rate) > YP_RAD(40) && i > drive_ticks + 30) {
                assert(plan.small_ff * plan.big_rate < 0);
                held = 1;
            }
        }
        peak_small = fmaxf(peak_small, fabsf(YP_DEG(plan.small_ref)));
        peak_rate = fmaxf(peak_rate, fabsf(YP_DEG(plan.big_rate)));
    }
    if (drive_ticks < 300) assert(engage < 0 && held);
    else {
        assert(engage >= 39.8f && engage <= 40.3f);
        assert(peak_small < 48.0f && peak_rate > 89.9f);
    }
    NEAR(YP_DEG(locked - initial), sign * 60.0f * drive_ticks * CONTROL_DT, 0.05f);
    NEAR(plan.big_ref, locked, 1e-6f);
    NEAR(plan.small_ref, 0.0f, 1e-5f);
    assert(!plan.recenter && !plan.big_rate && !manual_yaw_active);
    printf("PASS manual yaw %+.1f deg: engage %.2f, peak small %.2f, peak base %.2f dps, release holds total\n",
           YP_DEG(locked - initial), engage, peak_small, peak_rate);
    gm->rx_buff[2] = gm->rx_buff[3] = 0;
    imu.YawTotalAngle = imu.Gyro[2] = sensed_small = 0;
    yaw_input(aligned, 2, 2);
    expect_stop();
}

static void replay_yaw_limits(void)
{
    const uint16_t aligned = YAW_CHASSIS_ALIGN_ECD;
    for (int sign = -1; sign <= 1; sign += 2) {
        replay_manual_yaw(sign, 150);
        replay_manual_yaw(sign, 750);
        replay_manual_yaw(sign, 1500);
        /* A stick released during home holds the offset until the LK speed
         * loop has handed off. Then center without changing total yaw. */
        start_home(aligned + sign * 600);
        for (int i = 0; i < 40; ++i) {
            manual_input(-sign * 330, 0, 0, 0);
            tick();
        }
        const float held_offset = plan.small_ref;
        yaw_input(aligned + sign * 333, 3, 2);
        assert(guard.source == CMD_YAW_HOME && !plan.recenter);
        NEAR(plan.small_ref, held_offset, 1e-6f);
        yaw_input(aligned + sign * 135, 3, 2);
        assert(guard.source == CMD_MANUAL && !plan.recenter);
        const float handoff_yaw = plan.yaw_ref;
        yaw_input(aligned, 3, 2);
        assert(plan.recenter && sign * plan.big_rate > 0);
        NEAR(plan.yaw_ref, handoff_yaw, 1e-6f);
        yaw_input(aligned, 2, 2);
        expect_stop();
        /* An opposite stick during centering cancels the old transfer. The
         * base brakes at the allowed slope and the GM takes the first step. */
        yaw_input(aligned, 3, 2);
        for (int i = 0; i < 125; ++i) {
            manual_input(-sign * 660, 0, 0, 0);
            tick();
        }
        for (int i = 0; i < 40; ++i) yaw_input(aligned, 3, 2);
        assert(plan.recenter && sign * plan.big_rate > 0);
        const YawPitchState turning = plan;
        manual_input(sign * 660, 0, 0, 0);
        tick();
        assert(!plan.recenter && sign * (plan.small_ref - turning.small_ref) < 0);
        NEAR(plan.big_rate, turning.big_rate - sign * YP_BIG_ACCEL * CONTROL_DT, 1e-6f);
        yaw_input(aligned, 2, 2);
        expect_stop();
        /* The base lags during a long sweep. Avoid a backlog beyond the small
         * axis travel, and never let an old integral push past the soft limit. */
        yaw_input(aligned, 2, 2);
        yaw_input(aligned, 3, 2);
        for (int i = 0; i < 1200; ++i) {
            if (i % 7 == 0) manual_input(-sign * 660, 0, 0, 0);
            tick();
            assert(fabsf(target.yaw) <= YP_SMALL_RANGE + 1e-6f);
        }
        PIDInstance *small = &small_yaw_motor->motor_controller.speed_PID;
        assert(small->Iout == sign * 10000 && small_tx == sign * 25000);
        assert(big_yaw_motor->speed_PID.Iout == sign * 200);
        NEAR(YP_DEG(big_yaw_motor->speed_PID.Ref), sign * 120.0f, 0.001f);
        assert(plan.small_limited && !plan.small_ff);
        pitch_motor->motor_controller.speed_PID.Iout = -500;
        sensed_small = sign * 55.3f;
        yaw_input(aligned, 3, 2);
        assert(sign * small_tx < 0 && sign * small->Iout <= 0);
        NEAR(pitch_motor->motor_controller.speed_PID.Iout, -500.0f, 0.01f);
        small->Iout = -sign * 800;
        manual_input(sign * 660, 0, 0, 0);
        tick();
        assert(sign * small_tx < 0 && sign * small->Iout <= -800);
        assert(fabsf(plan.yaw_ref) < YP_RAD(54.9f));
        sensed_small = 0;
        yaw_input(aligned, 2, 2);
        expect_stop();
    }
    puts("PASS yaw saturation: bounded stick target, reversal, both soft stops, independent pitch I");
}

static void replay(void)
{
    RobotCMDInit();
    GimbalInit();
    ShootInit();
    replay_yaw_start();
    remote(3, 2, 0);
    tick();
    expect_stop(); /* startup in RUN */
    remote(2, 2, 0);
    tick();
    expect_stop();
    remote(3, 2, 0);
    tick();
    assert(guard.source == CMD_MANUAL && gimbal_cmd_send.clear_pid);
    NEAR(gimbal_cmd_send.pitch, PITCH_ZERO_DEG, 0.04f);
    assert(big_yaw_motor->other_angle_feedback_ptr == &imu.YawTotalAngle);
    assert(big_yaw_motor->other_speed_feedback_ptr == &imu.Gyro[2]);
    NEAR(YP_DEG(big_yaw_motor->angle_PID.Kp), 7.0f, 0.0001f);
    NEAR(YP_DEG(big_yaw_motor->angle_PID.MaxOut), 120.0f, 0.0001f);
    NEAR(big_yaw_motor->speed_PID.Kp, 213.4146f, 0.001f);
    NEAR(big_yaw_motor->speed_PID.Ki, 609.7561f, 0.001f);
    NEAR(big_yaw_motor->speed_PID.MaxOut, 2000.0f, 0.001f);
    NEAR(big_yaw_motor->speed_PID.IntegralLimit, 200.0f, 0.001f);
    NEAR(small_yaw_motor->motor_controller.speed_PID.Kp, 66.2448f, 0.001f);
    NEAR(small_yaw_motor->motor_controller.speed_PID.Ki, 397.4687f, 0.001f);
    NEAR(pitch_motor->motor_controller.speed_PID.Kp, 4.4163f, 0.001f);
    NEAR(pitch_motor->motor_controller.speed_PID.Ki, 28.7061f, 0.001f);
    assert(pitch_motor->motor_controller.speed_PID.Improve & PID_ChangingIntegrationRate);
    assert(pitch_motor->motor_controller.speed_PID.CoefA == 440.0f);
    assert(pitch_motor->motor_controller.speed_PID.CoefB == 150.0f);
    assert(pitch_motor->motor_controller.angle_PID.MaxOut == 1000);
    assert(small_yaw_motor->motor_controller.angle_PID.MaxOut == 1000);
    assert(pitch_motor->motor_controller.speed_PID.IntegralLimit == 10000);
    assert(small_yaw_motor->motor_controller.speed_PID.IntegralLimit == 10000);
    assert(small_yaw_motor->motor_controller.speed_PID.MaxOut == 25000);
    assert(pitch_motor->motor_controller.speed_PID.MaxOut == 25000);
    for (unsigned i = 1; i <= 16; ++i) {
        if (i > 1) tick();
        NEAR(pitch_hold_raw, -5750.0f * i / 16.0f, 1.0f);
    }
    for (unsigned i = 0; i < 3; i++) tick();
    NEAR(pitch_hold_raw, -5750.0f, 1.0f);
    pitch_motor->motor_controller.speed_PID.Iout = 1200.0f;

    /* Ignore any EC cached before entry. No old pitch gets remapped twice. */
    remote(3, 3, 0);
    vision(0xec, AUTO_AIM, -20, -90);
    tick();
    assert(!guard.aim_live && !gimbal_cmd_send.clear_pid);
    NEAR(pitch_motor->motor_controller.speed_PID.Iout, 1200.0f, 0.01f);
    NEAR(pitch_hold_raw, -5750.0f, 1.0f);
    NEAR(gimbal_cmd_send.pitch, PITCH_ZERO_DEG, 0.04f);
    tick();
    assert(!gimbal_cmd_send.clear_pid);
    NEAR(gimbal_cmd_send.pitch, PITCH_ZERO_DEG, 0.04f);

    chassis_encoder += 16384; /* base offset +90 deg, IMU yaw still zero */
    vision(0xed, 2, 1, 0);
    vision(0xec, AUTO_AIM, 20, 90);
    tick();
    assert(guard.aim_live && guard.nav_live && !gimbal_cmd_send.clear_pid);
    NEAR(pitch_motor->motor_controller.speed_PID.Iout, 1200.0f, 0.01f);
    NEAR(pitch_hold_raw, -5750.0f, 1.0f);
    assert(gimbal_cmd_send.tracking_weight == 0.0f);
    NEAR(YP_DEG(plan.big_goal), 35, 0.001f);
    NEAR(wire.vx, 0, 0.001f);
    NEAR(wire.vy, 955, 0.001f);
    NEAR(pitch_motor->motor_controller.angle_PID.Kp, 180, 0.001f);
    assert(!shoot_cmd_send.shoot_mode);
    /* A prior trigger may never leak through the AUTO_AIM-only branch. */
    guard.shoot_enabled = 1;
    shoot_cmd_send.shoot_mode = SHOOT_ON;

    /* Supply ideal encoder tracking. This checks allocation, not plant dynamics. */
    for (int i = 1; i <= 1700; ++i) {
        imu.YawTotalAngle = YP_DEG(plan.big_ref);
        imu.Gyro[2] = plan.big_rate;
        sensed_small = YP_DEG(plan.small_ref);
        sensed_pitch = PitchOutputDeg(gimbal_cmd_send.pitch);
        if (i % 10 == 0) {
            remote(3, 3, 0);
            vision(0xec, AUTO_AIM, 20, 90);
        }
        tick();
        assert(guard.aim_live && !gimbal_cmd_send.clear_pid && !shoot_cmd_send.shoot_mode);
        if (i >= 50) assert(!guard.nav_live && !wire.chassis_mode && !wire.vx && !wire.vy);
        if (i == 50) NEAR(gimbal_cmd_send.tracking_weight, 0.5f, 0.0001f);
        if (i == 120) {
            assert(gimbal_cmd_send.pitch_ff_deg_s < -15.0f); /* positive output, negative motor */
            assert(gimbal_cmd_send.small_ff_deg_s > 0.0f);
            NEAR(gimbal_cmd_send.small_ff_deg_s + YP_DEG(imu.Gyro[2]),
                 YP_DEG(plan.yaw_track_rate), 0.001f);
        }
        assert(fabsf(gimbal_cmd_send.pitch_ff_deg_s) <= 20.001f);
        assert(gimbal_cmd_send.pitch >= PITCH_MOTOR_MIN);
        if (i >= 101) NEAR(gimbal_cmd_send.tracking_weight, 1.0f, 0.0001f);
        NEAR(pitch_motor->motor_controller.angle_PID.Kp, 180, 0.001f);
        NEAR(small_yaw_motor->motor_controller.angle_PID.Kp, 6, 0.001f);
        NEAR(YP_DEG(big_yaw_motor->angle_PID.Kp), 7.0f, 0.0001f);
    }
    NEAR(gimbal_cmd_send.big_yaw, 35, 0.001f);
    NEAR(gimbal_cmd_send.small_yaw - SMALL_ZERO_DEG, 55, 0.001f);
    NEAR(YP_DEG(plan.pitch_ref), 20, 0.001f);
    NEAR(gimbal_cmd_send.pitch, -101.48f, 0.001f);
    vision(0xec, AUTO_AIM, 0, 70);
    vision(0xed, 1, 1e20f, 1);
    tick();
    assert(!wire.chassis_mode && gimbal_cmd_send.pitch > -101.45f);
    NEAR(YP_DEG(plan.hold), 35, 0.001f);

    /* EC expires despite healthy ED. Reacquisition starts a single new transition. */
    for (int i = 1; i <= 50; ++i) {
        if (i % 10 == 0) {
            remote(3, 3, 0);
            vision(0xed, 1, 0.1f, 0);
        }
        tick();
    }
    assert(!guard.aim_live && guard.nav_live && !gimbal_cmd_send.clear_pid);
    assert(pitch_hold_raw < -3375);
    assert(!guard.shoot_enabled && !shoot_cmd_send.shoot_mode);
    NEAR(gimbal_cmd_send.big_yaw, imu.YawTotalAngle, 0.001f);
    tick();
    assert(!gimbal_cmd_send.clear_pid);
    vision(0xec, AUTO_AIM, -10, -90);
    tick();
    assert(!gimbal_cmd_send.clear_pid && guard.aim_live && gimbal_cmd_send.tracking_weight == 0);
    remote(3, 2, 0);
    tick();
    assert(guard.source == CMD_MANUAL && !gimbal_cmd_send.clear_pid);
    assert(pitch_hold_raw < -3375);
    assert(!guard.shoot_enabled);
    remote(1, 2, 0);
    tick();
    assert(wire.chassis_mode == CHASSIS_ROTATE);
    for (int i = 0; i < 50; ++i) tick();
    expect_stop();
    remote(1, 2, -660);
    tick();
    expect_stop();
    chassis_encoder = YAW_CHASSIS_ALIGN_ECD; /* earlier navigation case used a 90 deg offset */
    remote(2, 2, 0);
    tick();
    remote(3, 2, -660);
    tick();
    assert(guard.source == CMD_MANUAL && !guard.shoot_enabled);
    sensed_pitch = -50.0f; /* implausible encoder startup */
    tick();
    expect_stop();
    sensed_pitch = 0;
    tick();
    expect_stop();
    remote(2, 2, 0);
    tick();
    remote(3, 2, 0);
    tick();
    assert(guard.source == CMD_MANUAL);
    lose_imu_before_commit = 1;
    tick();
    expect_stop();
    lose_imu_before_commit = 0;
    imu_ok = 1;
    tick();
    expect_stop();
    remote(2, 2, 0);
    tick();
    remote(3, 2, 0);
    tick();
    assert(guard.source == CMD_MANUAL);
    /* The current sample is fresh, but the previous sample was 20 ms ago. */
    small_yaw_motor->guard.feedback_ms = mock_ms - 20u;
    tick();
    expect_stop();
    tick();
    expect_stop();
    puts("PASS control: DT7 / EC / ED -> command -> 3-axis PID -> CAN, timeout and re-arm");
    replay_pitch_stops();
    replay_pitch_hold();
    replay_yaw_limits();
}

static void trajectory(float initial, float yaw, float pitch, float big, float small)
{
    YawPitchState s;
    YawPitchFeedback m = {.big = YP_RAD(initial)};
    YawPitchTarget goal = {YP_RAD(yaw), YP_RAD(pitch)};
    YawPitchReset(&s, m);
    for (int i = 0; i < 3000; ++i) {
        YawPitchState prev = s;
        const float dt = (i % 2 ? 0.0022f : 0.0018f);
        assert(YawPitchStep(&s, m, goal, YP_VISION, dt));
        NEAR(YP_DEG(s.big_goal), big, 0.002f);
        assert(fabsf(s.big_rate - prev.big_rate) <= YP_BIG_ACCEL * dt + 1e-6f);
        assert(fabsf(s.big_rate) <= YP_BIG_RATE + 1e-6f);
        assert(fabsf(s.yaw_ref - prev.yaw_ref) <= YP_YAW_RATE * dt + 1e-6f);
        assert(fabsf(s.pitch_ref - prev.pitch_ref) <= YP_PITCH_RATE * dt + 1e-6f);
        assert(fabsf(s.small_ref) <= YP_SMALL_RANGE);
        if (s.small_limited) assert(s.small_ff == 0.0f);
        if (fabsf(s.small_ref) < YP_RAD(49.0f)) {
            const float dv = YP_FF_ACCEL * dt;
            /* 180 deg/s opposed motion needs 100 ms to unload at 1800 deg/s^2. */
            const float bound = (YP_RAD(54.75f) - fabsf(s.small_ref)) / 0.1f;
            const float wanted = YawPitchClamp(s.yaw_track_rate - m.big_rate, -bound, bound);
            NEAR(s.small_ff, prev.small_ff + YawPitchClamp(wanted - prev.small_ff, -dv, dv), 2e-6f);
        }
        assert(fabsf(s.yaw_track_rate) <= YP_YAW_RATE + 1e-6f);
        assert(fabsf(s.pitch_track_rate) <= YP_PITCH_RATE + 1e-6f);
        assert(fabsf(s.pitch_track_rate - prev.pitch_track_rate) <= YP_PITCH_FF_ACCEL * dt + 1e-6f);
        assert(fabsf(s.small_ff - prev.small_ff) <= YP_FF_ACCEL * dt + 1e-6f);
        m = (YawPitchFeedback){s.big_ref, s.small_ref, s.pitch_ref, s.big_rate};
    }
    NEAR(YP_DEG(s.big_ref), big, 0.002f);
    NEAR(YP_DEG(s.hold), big, 0.002f);
    NEAR(YP_DEG(s.small_ref), small, 0.002f);
    NEAR(YP_DEG(s.pitch_ref), YawPitchClamp(pitch, -20, 20), 0.001f);
    assert(s.big_rate == 0);
    printf("H=%g yaw=%g pitch=%g -> big=%.2f small=%.2f pitch=%.2f (motor-limited %.2f)\n",
        initial, yaw, pitch, YP_DEG(s.big_ref), YP_DEG(s.small_ref), YP_DEG(s.pitch_ref),
        YP_DEG(ReachablePitchRad(s.pitch_ref)));
}

static void opposing_motion(void)
{
    /* Large axis moving opposite the requested sweep. Exercise both stops. */
    static const float rates[] = {0, 15, 30, 40, 45, 55, 68, 80, 90, 100, 115, 120};
    for (int sign = -1; sign <= 1; sign += 2) {
        for (unsigned i = 0; i < sizeof rates / sizeof rates[0]; i++) {
            YawPitchState s;
            YawPitchFeedback m = {.big_rate = -sign * YP_RAD(rates[i])};
            YawPitchTarget goal = {.yaw = sign * YP_RAD(180)};
            YawPitchReset(&s, m);
            for (int k = 0; k < 650 && !s.small_limited; k++) {
                float prev = s.small_ff;
                assert(YawPitchStep(&s, m, goal, YP_VISION, CONTROL_DT));
                assert(fabsf(s.small_ff - prev) <= YP_FF_ACCEL * CONTROL_DT + 2e-6f);
                m.big += m.big_rate * CONTROL_DT;
                m.small = s.small_ref;
            }
            assert(s.small_limited && s.small_ff == 0);
        }
    }
    puts("PASS small-axis limit: 24 opposed sweeps, up to 180 deg/s closing speed");
}

static void planner(void)
{
    opposing_motion();
    /* With a faster base, a distant vision goal must not run ahead of the
     * total yaw ramp. A replacement on the same side can still retreat. */
    for (int sign = -1; sign <= 1; sign += 2) {
        YawPitchFeedback measured = {0};
        YawPitchState state;
        YawPitchReset(&state, measured);
        for (int i = 0; i < 2000; ++i) {
            const YawPitchTarget input = {.yaw = YP_RAD(sign * (i < 400 ? 150 : 65))};
            const float prev = state.big_rate;
            assert(YawPitchStep(&state, measured, input, YP_VISION, CONTROL_DT));
            assert(fabsf(state.big_rate - prev) <= YP_BIG_ACCEL * CONTROL_DT + 1e-6f);
            if (i < 400) assert(sign * (state.yaw_ref - state.big_ref) >= -1e-5f);
            measured = (YawPitchFeedback){state.big_ref, state.small_ref, 0, state.big_rate};
        }
        NEAR(YP_DEG(state.big_ref), sign * 10.0f, 0.001f);
        NEAR(YP_DEG(state.small_ref), sign * 55.0f, 0.001f);
    }
    puts("PASS vision: ramp lead and same-side retargeting in both directions");
    trajectory(0,45,-10,0,45);
    trajectory(0,55,0,0,55);
    trajectory(0,56,0,1,55);
    trajectory(0,90,20,35,55);
    trajectory(0,-90,-20,-35,-55);
    trajectory(0,150,26,95,55);
    trajectory(35,70,5,35,35);
    trajectory(35,0,0,35,-35);
    trajectory(35,-90,0,-35,-55);
    trajectory(179,181,1,179,2);
    NEAR(YP_DEG(YawPitchUnwrap(YP_RAD(-179),YP_RAD(179))),181,0.001f);
    YawPitchState s;
    YawPitchFeedback m = {0};
    YawPitchTarget goal = {YP_RAD(90), 0};
    YawPitchReset(&s, m);
    assert(!YawPitchStep(&s, m, goal, YP_MANUAL, 0));
    assert(!YawPitchStep(&s, m, (YawPitchTarget){NAN,0}, YP_MANUAL, CONTROL_DT));
    m.small = YP_RAD(-51);
    assert(YawPitchStep(&s, m, goal, YP_MANUAL, CONTROL_DT) && !s.recenter);
    m.small = YP_RAD(39);
    assert(YawPitchStep(&s, m, goal, YP_MANUAL, CONTROL_DT) && !s.recenter);
    m.small = YP_RAD(40);
    assert(YawPitchStep(&s, m, goal, YP_MANUAL, CONTROL_DT) && s.recenter);
    NEAR(s.big_goal, goal.yaw, 1e-6f);
    for (int i = 0; i < 2200; ++i) {
        m = (YawPitchFeedback){s.big_ref, s.small_ref, s.pitch_ref, s.big_rate};
        assert(YawPitchStep(&s, m, goal, YP_MANUAL, CONTROL_DT));
    }
    assert(!s.recenter);
    NEAR(YP_DEG(s.hold), 90.0f, 0.001f);
    NEAR(s.small_ref, 0.0f, 1e-5f);
    m = (YawPitchFeedback){.small = YP_RAD(-50)};
    YawPitchReset(&s, m);
    assert(YawPitchStep(&s,m,(YawPitchTarget){YP_RAD(-90),0},YP_MANUAL,CONTROL_DT));
    assert(s.recenter && s.big_rate < 0);
    m = (YawPitchFeedback){.big_rate = YP_RAD(17)};
    YawPitchReset(&s, m);
    for (int i = 0; i < 500; ++i) assert(YawPitchStep(&s,m,goal,YP_VISION,CONTROL_DT));
    /* Frozen big encoder: the small reference must subtract the measurement, not the plan. */
    assert(s.small_limited && !s.small_ff && s.big_ref > YP_RAD(20));
    m.big = YP_RAD(30);
    assert(YawPitchStep(&s, m, goal, YP_VISION, CONTROL_DT));
    NEAR(s.small_ref, s.yaw_ref - m.big, 1e-6f);
    assert(fabsf(s.small_ff) <= YP_FF_ACCEL * CONTROL_DT);
    for (int i=0; i<16; ++i) assert(YawPitchStep(&s,m,goal,YP_VISION,CONTROL_DT));
    NEAR(s.small_ff, s.yaw_track_rate - m.big_rate, 1e-6f);
    NEAR(YP_DEG(s.yaw_track_rate), 60, 1e-4f);
    for (int i=0; i<20; ++i) {
        float ff = s.small_ff;
        assert(YawPitchStep(&s,m,(YawPitchTarget){s.yaw_ref,0},YP_HOLD,CONTROL_DT));
        assert(fabsf(s.small_ff - ff) <= YP_FF_ACCEL * CONTROL_DT + 1e-6f);
    }
    NEAR(s.small_ff, -m.big_rate, 1e-6f);
    assert(s.yaw_track_rate == 0);
    goal.yaw = YP_RAD(-90);
    for (int i=0; i<2500; ++i) {
        float rate = s.big_rate;
        assert(YawPitchStep(&s,m,goal,YP_VISION,CONTROL_DT));
        assert(fabsf(s.big_rate - rate) <= YP_BIG_ACCEL * CONTROL_DT + 1e-6f);
    }
    NEAR(YP_DEG(s.hold), -35, 0.001f);
    puts("PASS planner: allocation, limits, jitter, recenter, wrap, feedback and reversal");
}

static void replay_recenter_error(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        /* 80.002 s snapshot and its mirror. Use a nonzero origin to ensure
         * that the correction is independent of the continuous turn count. */
        const float origin = YP_RAD(sign * 361.93108f);
        YawPitchFeedback m = {origin + YP_RAD(sign * 13.45922f), YP_RAD(sign * 6.45224f),
                              0, YP_RAD(sign * 54.68f)};
        const YawPitchTarget locked = {origin + YP_RAD(sign * 16.82605f), 0};
        YawPitchState s;
        YawPitchReset(&s, m);
        s.yaw_ref = locked.yaw;
        s.small_ff = -m.big_rate;
        for (int i = 0; i < 20; ++i) {
            const float ff = s.small_ff;
            assert(YawPitchStep(&s, m, locked, YP_RECENTER, CONTROL_DT));
            NEAR(s.yaw_ref, locked.yaw, 1e-6f);
            NEAR(s.small_ref, locked.yaw - m.big, 1e-6f);
            assert(fabsf(s.small_ff - ff) <= YP_FF_ACCEL * CONTROL_DT + 1e-6f);
        }
        assert(sign * (s.small_ff + m.big_rate) < -YP_RAD(10));
        assert(fabsf(s.small_ff + m.big_rate) <= YP_RAD(30.01f));

        /* Changing source or reversing the stick must stop applying old error. */
        const YawPitchMode modes[] = {YP_HOLD, YP_MANUAL, YP_VISION, YP_HOME};
        for (unsigned j = 0; j < sizeof(modes) / sizeof(modes[0]); ++j) {
            YawPitchState next = s;
            if (modes[j] == YP_HOLD) YawPitchBeginHold(&next, m);
            for (int i = 0; i < 30; ++i) {
                const float ff = next.small_ff;
                assert(YawPitchStep(&next, m, locked, modes[j], CONTROL_DT));
                assert(fabsf(next.small_ff - ff) <= YP_FF_ACCEL * CONTROL_DT + 1e-6f);
            }
            NEAR(next.small_ff, modes[j] == YP_HOME ? 0.0f : -m.big_rate, 1e-5f);
        }
        /* Only a continuous handover to hold fades out the braking feedback. */
        assert(YawPitchStep(&s, m, locked, YP_HOLD, CONTROL_DT));
        assert(sign * (s.small_ff + m.big_rate) < -YP_RAD(10));
        for (int i = 0; i < 350; ++i)
            assert(YawPitchStep(&s, m, locked, YP_HOLD, CONTROL_DT));
        NEAR(s.small_ff, -m.big_rate, 1e-5f);

        /* One encoder count of noise around the ideal inverse trajectory. */
        YawPitchReset(&s, m);
        s.yaw_ref = locked.yaw;
        s.small_ff = -m.big_rate;
        for (int i = 0; i < 50; ++i) {
            m.small = locked.yaw - m.big + YP_RAD((i & 1) ? .044f : -.044f);
            assert(YawPitchStep(&s, m, locked, YP_RECENTER, CONTROL_DT));
            NEAR(s.small_ff, -m.big_rate, 1e-6f);
        }
        /* Real axis near the stop, even while the commanded relative angle is safe. */
        m.small = sign * (YP_SMALL_RANGE - YP_RAD(.1f));
        for (int i = 0; i < 16; ++i)
            assert(YawPitchStep(&s, m, locked, YP_RECENTER, CONTROL_DT));
        NEAR(s.small_ff, -m.big_rate, 1e-6f);
        m.big = locked.yaw - sign * YP_SMALL_RANGE * 1.01f;
        assert(YawPitchStep(&s, m, locked, YP_RECENTER, CONTROL_DT));
        assert(s.small_limited && !s.small_ff);
    }
    puts("PASS release: measured lag, mirror, velocity bound, reset, jitter and travel limit");
}

static void replay_pitch_disturbance(void)
{
    /* Motor speeds observed near the low stop. The load biases and the
     * 12 degree return error are test conditions, not synchronous samples. */
    const float measured[] = {640.62f, -774.33f, 644.16f};
    const float initial_i[] = {0.0f, -3000.0f, -5500.0f};
    const float gravity = PitchGravityRaw(PitchMotorDeg(-37.0f), GM6020_VOLTAGE_CMD_MAX);
    const float ref = MotorClamp(PITCH_MOTOR_PER_OUTPUT * 12.0f * PITCH_ANGLE_KP, PITCH_RATE_LIMIT_DPS);
    PID_Init_Config_s cfg = {
        .Kp = PITCH_SPEED_KP * GM_SCALE, .Ki = PITCH_SPEED_KI * GM_SCALE,
        .MaxOut = GM6020_VOLTAGE_CMD_MAX, .IntegralLimit = PITCH_SPEED_I_LIMIT_RAW,
        .CoefA = PITCH_SPEED_I_FADE_DPS, .CoefB = PITCH_SPEED_I_FULL_DPS,
        .Improve = PID_FLAGS | PID_ChangingIntegrationRate
    };
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            PIDInstance speed;
            PIDInit(&speed, &cfg);
            speed.Iout = initial_i[j];
            speed.Last_Err = ref - measured[i];
            ++mock_ms;
            float u = MotorGimbalOutput(&speed, measured[i], ref, gravity, GM6020_VOLTAGE_CMD_MAX);
            assert(isfinite(u) && fabsf(u) < 18000.0f);
            assert(speed.Pout * (ref - measured[i]) > 0.0f);
        }
    }
    for (int side = -1; side <= 1; side += 2) {
        /* A held 4 degree deflection must resist immediately without
         * charging I for the duration of the push. Then allow braking. */
        PIDInstance speed;
        PIDInit(&speed, &cfg);
        speed.Iout = side * 500.0f;
        const float returning = side * 4.0f * PITCH_ANGLE_KP;
        for (int ms = 0; ms < 320; ++ms) {
            ++mock_ms;
            float u = MotorGimbalOutput(&speed, 0, returning, -5750.0f, GM6020_VOLTAGE_CMD_MAX);
            NEAR(u, -5750.0f + side * (500.0f + 3179.75f), 0.1f);
            NEAR(speed.Iout, side * 500.0f, 0.01f);
        }
        ++mock_ms;
        MotorGimbalOutput(&speed, side * 660.0f, 0, -5750.0f, GM6020_VOLTAGE_CMD_MAX);
        assert(side * speed.Pout < 0);
        ++mock_ms;
        MotorGimbalOutput(&speed, side * 660.0f, 0, -5750.0f, GM6020_VOLTAGE_CMD_MAX);
        assert(side * speed.Iout < 500.0f);
        const float rate = -16.0f * side;
        NEAR(PitchFrictionRaw(PITCH_ZERO_DEG, rate), -1550.0f * side, 0.01f);
        NEAR(PitchFrictionRaw(PitchMotorDeg(side * 19.0f), rate), -775.0f * side, 0.02f);
        NEAR(PitchFrictionRaw(PitchMotorDeg(side * 20.0f), rate), 0.0f, 0.02f);
        NEAR(PitchFrictionRaw(PitchMotorDeg(side * 20.0f), -rate), 1550.0f * side, 0.01f);
    }
    assert(PitchFrictionRaw(PITCH_ZERO_DEG, 0.0f) == 0.0f);
    puts("PASS Pitch: 9 speed/load disturbances, bidirectional friction taper and hold");
}

static void replay_pitch_recovery(void)
{
    const float zero = PITCH_ZERO_DEG;
    for (int sign = -1; sign <= 1; sign += 2) {
        PitchRecovery s = {0};
        float extra = 0.0f;
        for (int i = 0; i < 200; ++i)
            assert(PitchRecoveryStep(&s, zero, zero + sign * 0.5f, sign * 20.0f, CONTROL_DT) == 0);

        /* A steady load sees continuous support, independent of the stick or I. */
        for (int i = 0; i < 1500; ++i)
            extra = PitchRecoveryStep(&s, zero, zero + sign * 4.0f, 0, CONTROL_DT);
        NEAR(sign * extra, 1876.0f, 0.01f);
        for (int i = 0; i < 150; ++i)
            extra = PitchRecoveryStep(&s, zero, zero + sign * 12.0f, 0, CONTROL_DT);
        NEAR(sign * extra, 3600.0f, 0.01f);

        /* Approaching fast at 4 degrees remaining must already brake. */
        for (int i = 0; i < 40; ++i) {
            extra = PitchRecoveryStep(&s, zero, zero + sign * 4.0f, sign * 144.0f, CONTROL_DT);
            assert(fabsf(extra) <= PITCH_RECOVERY_LIMIT_RAW);
        }
        assert(sign * extra < -3000);
        const float stop = sign > 0 ? PITCH_MOTOR_MIN : PITCH_MOTOR_MAX;
        assert(PitchRecoveryStep(&s, stop, stop, sign * 144.0f, CONTROL_DT) == 0);
        assert(!s.stage_raw && !s.output_raw);
        for (int i = 0; i < 120; ++i)
            extra = PitchRecoveryStep(&s, stop, zero, 0, CONTROL_DT);
        NEAR(sign * extra, 3600.0f, 0.01f);
        for (int i = 0; i < 150; ++i)
            extra = PitchRecoveryStep(&s, zero, zero, 0, CONTROL_DT);
        NEAR(extra, 0.0f, 0.01f);
    }
    puts("PASS Pitch recovery: steady force, speed damping, dead zones, both stops and release");
}

int main(void)
{
    replay_pitch_recovery();
    NEAR(PitchGravityRaw(PITCH_ZERO_DEG, 25000), -5750.0f, 0.05f);
    const float close = YP_RAD(19.9f);
    assert(PitchApproach(close, YP_RAD(20), CONTROL_DT) < close + YP_RAD(0.001f));
    assert(PitchApproach(close, 0, CONTROL_DT) < close - YP_PITCH_RATE * CONTROL_DT);
    assert(PitchApproach(YP_RAD(-19.9f), YP_RAD(-20), CONTROL_DT) > YP_RAD(-19.901f));
    NEAR(PitchGravityRaw(PitchMotorDeg(14), 25000), -5821.12f, 0.1f);
    NEAR(PitchGravityRaw(PitchMotorDeg(20), 25000), -5745.25f, 0.1f);
    NEAR(PitchGravityRaw(PitchMotorDeg(-20), 25000), -5061.21f, 0.1f);
    for (int ecd = 5735; ecd <= 7236; ++ecd) {
        const float gravity = PitchGravityRaw(ecd * (360.0f / 8192.0f) - 360.0f, 25000);
        assert(gravity <= 0 && -gravity < PITCH_SPEED_I_LIMIT_RAW);
    }
    assert(PitchGravityRaw(PITCH_MOTOR_MIN, 25000) == 0);
    assert(PitchGravityRaw(PITCH_MOTOR_MAX, 25000) < 0);
    NEAR(PitchMotorDeg(YP_DEG(ReachablePitchRad(YP_RAD(90)))), -101.48f, 0.001f);
    NEAR(PitchMotorDeg(YP_DEG(ReachablePitchRad(YP_RAD(-90)))), -61.48f, 0.001f);
    NEAR(PitchMotorDeg(90), -107.98f, 0.001f);
    NEAR(PitchMotorDeg(-90), -42.01f, 0.001f);
    float q[4];
    assert(!InitialTiltQuaternion((float[3]){0}, q));
    assert(!InitialTiltQuaternion((float[3]){NAN, 0, 1}, q));
    assert(InitialTiltQuaternion((float[3]){0, 0, 9.81f}, q));
    assert(q[0] == 1 && q[1] == 0 && q[2] == 0 && q[3] == 0);
    assert(InitialTiltQuaternion((float[3]){0, 0, -9.81f}, q));
    assert(q[1] == 1 && q[0] == 0);
    assert(InitialTiltQuaternion((float[3]){1, 0, 1}, q));
    NEAR(q[2], -sinf(YP_RAD(22.5f)), 1e-6f);
    puts("PASS initial attitude: level, tilted, inverted and invalid");
    planner();
    replay_recenter_error();
    replay();
    replay_pitch_disturbance();
    return 0;
}
