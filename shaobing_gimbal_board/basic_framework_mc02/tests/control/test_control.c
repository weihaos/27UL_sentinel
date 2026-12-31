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
static attitude_t imu;
static uint8_t imu_ok = 1;
static uint8_t lose_imu_before_commit;
static float sensed_small, sensed_pitch;
static uint16_t chassis_encoder = YAW_CHASSIS_ALIGN_ECD;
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

static void dji_feedback(DJIMotorInstance *m, float deg)
{
    CANInstance *can = m->motor_can_instance;
    uint16_t e = (uint16_t)lroundf((deg < 0 ? deg + 360.0f : deg) * (8192.0f/360.0f));
    can->rx_len = 8;
    can->rx_buff[0] = e >> 8;
    can->rx_buff[1] = (uint8_t)e;
    can->can_module_callback(can);
}

static void tick(void)
{
    CANInstance *lk_bus = big_yaw_motor->motor_can_ins;
    lk_bus->rx_len = 8;
    lk_bus->rx_buff[6] = (uint8_t)chassis_encoder;
    lk_bus->rx_buff[7] = chassis_encoder >> 8;
    lk_bus->can_module_callback(lk_bus);
    dji_feedback(small_yaw_motor, SMALL_ZERO_DEG + sensed_small);
    dji_feedback(pitch_motor, PITCH_ZERO_DEG - sensed_pitch);
    dji_feedback(friction_l, 0);
    dji_feedback(friction_r, 0);
    dji_feedback(loader, 0);
    GimbalSample();
    RobotCMDTask();
    if (lose_imu_before_commit) imu_ok = 0;
    RobotCMDCommit(GimbalTask());
    ShootTask();
    RobotCMDSend();
    assert(irq_mask == 0);
    for (int i = 0; i < 2; ++i) {
        LKMotorControl();
        DJIMotorControl();
        ++mock_ms;
    }
}

static void expect_stop(void)
{
    assert(guard.source == CMD_STOP && !guard.shoot_enabled);
    assert(!wire.chassis_mode && !wire.vx && !wire.vy && !wire.wz);
    assert(!shoot_cmd_send.shoot_mode && !gimbal_cmd_send.gimbal_mode);
    assert(big_yaw_motor->stop_flag == MOTOR_STOP && pitch_motor->stop_flag == MOTOR_STOP);
    assert(!pitch_motor->motor_controller.speed_PID.Iout);
}

static void replay(void)
{
    RobotCMDInit();
    GimbalInit();
    ShootInit();
    remote(3, 2, 0);
    tick();
    expect_stop(); /* startup in RUN */
    remote(2, 2, 0);
    tick();
    expect_stop();
    remote(3, 2, 0);
    tick();
    assert(guard.source == CMD_MANUAL && gimbal_cmd_send.clear_pid);
    NEAR(gimbal_cmd_send.pitch, -76.0f, 0.04f);
    assert(big_yaw_motor->other_angle_feedback_ptr == &imu.YawTotalAngle);
    assert(big_yaw_motor->other_speed_feedback_ptr == &imu.Gyro[2]);
    NEAR(YP_DEG(big_yaw_motor->angle_PID.Kp), 2.5f, 0.0001f);
    NEAR(big_yaw_motor->speed_PID.Kp, 213.4146f, 0.001f);
    NEAR(big_yaw_motor->speed_PID.Ki, 685.9756f, 0.001f);
    NEAR(big_yaw_motor->speed_PID.MaxOut, 87.5f, 0.001f);
    NEAR(small_yaw_motor->motor_controller.speed_PID.Kp, 66.2448f, 0.001f);
    NEAR(small_yaw_motor->motor_controller.speed_PID.Ki, 397.4687f, 0.001f);
    NEAR(pitch_motor->motor_controller.speed_PID.Kp, 26.4979f, 0.001f);
    NEAR(pitch_motor->motor_controller.speed_PID.Ki, 88.3264f, 0.001f);
    assert(small_yaw_motor->motor_controller.speed_PID.MaxOut == 25000);
    assert(pitch_motor->motor_controller.speed_PID.MaxOut == 25000);
    NEAR(pitch_hold_raw, 0.5f * 4170.726f, 1.0f);
    tick();
    NEAR(pitch_hold_raw, 4170.726f, 1.0f);
    for (unsigned i = 0; i < 9; i++) tick();
    NEAR(pitch_hold_raw, 4170.726f, 1.0f);
    pitch_motor->motor_controller.speed_PID.Iout = 1200.0f;

    /* Ignore any EC cached before entry. No old pitch gets remapped twice. */
    remote(3, 3, 0);
    vision(0xec, AUTO_AIM, -20, -90);
    tick();
    assert(!guard.aim_live && !gimbal_cmd_send.clear_pid);
    NEAR(pitch_motor->motor_controller.speed_PID.Iout, 1200.0f, 0.01f);
    NEAR(pitch_hold_raw, 4170.726f, 1.0f);
    NEAR(gimbal_cmd_send.pitch, -76, 0.04f);
    tick();
    assert(!gimbal_cmd_send.clear_pid);
    NEAR(gimbal_cmd_send.pitch, -76, 0.04f);

    chassis_encoder += 16384; /* base offset +90 deg, IMU yaw still zero */
    vision(0xed, 2, 1, 0);
    vision(0xec, AUTO_AIM, 20, 90);
    tick();
    assert(guard.aim_live && guard.nav_live && !gimbal_cmd_send.clear_pid);
    NEAR(pitch_motor->motor_controller.speed_PID.Iout, 1200.0f, 0.01f);
    NEAR(pitch_hold_raw, 4170.726f, 1.0f);
    assert(gimbal_cmd_send.tracking_weight == 0.0f);
    NEAR(YP_DEG(plan.big_goal), 35, 0.001f);
    NEAR(wire.vx, 0, 0.001f);
    NEAR(wire.vy, 955, 0.001f);
    NEAR(pitch_motor->motor_controller.angle_PID.Kp, 6, 0.001f);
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
            assert(gimbal_cmd_send.small_ff_deg_s > 30.0f);
        }
        assert(fabsf(gimbal_cmd_send.pitch_ff_deg_s) <= 20.001f);
        assert(gimbal_cmd_send.pitch >= PITCH_MOTOR_MIN);
        if (i >= 101) NEAR(gimbal_cmd_send.tracking_weight, 1.0f, 0.0001f);
        NEAR(pitch_motor->motor_controller.angle_PID.Kp, 6, 0.001f);
        NEAR(small_yaw_motor->motor_controller.angle_PID.Kp, 6, 0.001f);
        NEAR(YP_DEG(big_yaw_motor->angle_PID.Kp), 2.5f, 0.0001f);
    }
    NEAR(gimbal_cmd_send.big_yaw, 35, 0.001f);
    NEAR(gimbal_cmd_send.small_yaw - SMALL_ZERO_DEG, 55, 0.001f);
    NEAR(YP_DEG(plan.pitch_ref), 14, 0.001f);
    NEAR(gimbal_cmd_send.pitch, -90, 0.001f);
    vision(0xec, AUTO_AIM, 0, 70);
    vision(0xed, 1, 1e20f, 1);
    tick();
    assert(!wire.chassis_mode && gimbal_cmd_send.pitch > -89.97f);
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
    assert(pitch_hold_raw > 4500);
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
    assert(pitch_hold_raw > 4500);
    assert(!guard.shoot_enabled);
    remote(1, 2, 0);
    tick();
    assert(wire.chassis_mode == CHASSIS_ROTATE);
    for (int i = 0; i < 50; ++i) tick();
    expect_stop();
    remote(1, 2, -660);
    tick();
    expect_stop();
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
            const float delta = s.yaw_track_rate - m.big_rate - prev.small_ff;
            NEAR(s.small_ff, prev.small_ff + YawPitchClamp(delta, -dv, dv), 1e-6f);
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
    static const float rates[] = {0, 15, 30, 40, 45, 55, 68, 80, 90};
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
    puts("PASS small-axis limit: 18 opposed sweeps, up to 150 deg/s closing speed");
}

static void planner(void)
{
    opposing_motion();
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
    m.small = YP_RAD(49);
    assert(YawPitchStep(&s, m, goal, YP_MANUAL, CONTROL_DT) && !s.recenter);
    m.small = YP_RAD(50);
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

int main(void)
{
    NEAR(PitchGravityRaw(-76, 25000), 4170.726f, 0.05f);
    const float close = YP_RAD(13.9f);
    assert(PitchApproach(close, YP_RAD(14), CONTROL_DT) < close + YP_RAD(0.001f));
    assert(PitchApproach(close, 0, CONTROL_DT) < close - YP_PITCH_RATE * CONTROL_DT);
    assert(PitchApproach(YP_RAD(-19.9f), YP_RAD(-20), CONTROL_DT) > YP_RAD(-19.901f));
    NEAR(PitchGravityRaw(-90, 25000), 4583.1f, 0.1f);
    NEAR(PitchGravityRaw(-56, 25000), 3161.1f, 0.1f);
    assert(PitchGravityRaw(-45, 25000) == 0);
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
    replay();
    return 0;
}
