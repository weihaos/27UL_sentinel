/* Exercise the actual CAN output in fresh processes, one per switching sequence. */
#define main control_suite
#define CANTransmit check_control_tx
#include "test_control.c"
#undef CANTransmit
#undef main

static int sample[2][3];
uint8_t CANTransmit(CANInstance *can, float timeout)
{
    const uint8_t *b = can->tx_buff;
    int slot = mock_ms & 1u;
    if (can->txconf.Identifier == 0x1ff)
        sample[slot][can->can_handle == &hfdcan1 ? 1 : 2] = (int16_t)(b[0]*256+b[1]);
    if (can->txconf.Identifier == 0x280)
        sample[slot][0] = (int16_t)(b[2]+b[3]*256);
    return check_control_tx(can, timeout);
}

static void report_edge(const char *tag)
{
    printf("%s,%lu,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d\n",
        tag,(unsigned long)mock_ms-2,guard.source,guard.aim_live,gimbal_cmd_send.clear_pid,
        YP_DEG(target.yaw),YP_DEG(plan.yaw_ref),YP_DEG(plan.big_ref),YP_DEG(plan.big_rate),
        YP_DEG(plan.small_ref),YP_DEG(plan.small_ff),YP_DEG(plan.pitch_ref),
        YP_DEG(big_yaw_motor->angle_PID.Kp),small_yaw_motor->motor_controller.angle_PID.Kp,
        pitch_motor->motor_controller.angle_PID.Kp,pitch_motor->motor_controller.speed_PID.Iout,
        sample[0][0],sample[1][0],sample[0][1],sample[1][1],sample[0][2],sample[1][2]);
}

static void cycle(unsigned right)
{
    const YawPitchState prev = plan;
    remote(3,right,0);
    tick();
    if (mock_ms <= 4) return; /* re-enable after STOP */
    assert(!gimbal_cmd_send.clear_pid && guard.source != CMD_STOP);
    assert(fabsf(plan.big_rate - prev.big_rate) <= YP_BIG_ACCEL * CONTROL_DT + 1e-6f);
    assert(fabsf(plan.yaw_ref - prev.yaw_ref) <= YP_YAW_RATE * CONTROL_DT + 1e-6f);
    assert(fabsf(plan.pitch_ref - prev.pitch_ref) <= YP_PITCH_RATE * CONTROL_DT + 1e-6f);
    assert(fabsf(plan.pitch_track_rate - prev.pitch_track_rate) <= YP_PITCH_FF_ACCEL * CONTROL_DT + 1e-6f);
    assert(fabsf(plan.small_ff - prev.small_ff) <= YP_FF_ACCEL * CONTROL_DT + 1e-6f);
    assert(sample[0][2] < 0 && sample[1][2] < 0);
}

static float tx_yaw(void)
{
    float degrees;
    assert(huart1.tx && huart1.tx_size == 16 && huart1.tx[0] == 0x78 && huart1.tx[15] == 0x88);
    memcpy(&degrees, huart1.tx + 6, sizeof(degrees));
    return degrees;
}

static void world_test(int sign)
{
    const uint16_t e = YAW_CHASSIS_ALIGN_ECD;
    imu.YawTotalAngle = 35;
    sensed_small = sign * 10.0f;
    start_home(e + 550);
    assert(!yaw_world.ready && !huart1.tx);
    vision(0xec, AUTO_AIM, 0, -72);
    imu.YawTotalAngle = 36;
    yaw_input(e + 320, 3, 2);
    assert(!yaw_world.ready && !huart1.tx);
    imu.YawTotalAngle = 37;
    yaw_input(e + 120, 3, 2);
    assert(yaw_home.phase == HOME_COMPLETE && yaw_world.ready);
    NEAR(yaw_world.origin_deg, 37, 0.0001f);
    NEAR(tx_yaw(), sign * 10.0f, 0.04f);
    NEAR(YP_DEG(plan.small_ref), sign * 10.0f, 0.04f);
    cycle(3);
    assert(!guard.aim_live);
    for (int i = 0; i < 900; ++i) {
        imu.YawTotalAngle = YP_DEG(plan.big_ref);
        imu.Gyro[2] = plan.big_rate;
        sensed_small = YP_DEG(plan.small_ref);
        if (!(i % 10)) vision(0xec, AUTO_AIM, 0, sign * 61.0f);
        cycle(3);
        assert(guard.aim_live);
        NEAR(tx_yaw(), imu.YawTotalAngle - 37.0f + sensed_small, 0.04f);
        assert(fabsf(YP_DEG(plan.small_ref)) <= 55.001f);
    }
    NEAR(gimbal_cmd_send.big_yaw - 37, sign * 6, 0.001f);
    NEAR(gimbal_cmd_send.small_yaw - SMALL_ZERO_DEG, sign * 55, 0.001f);
    NEAR(tx_yaw(), sign * 61, 0.04f);
    report_edge(sign > 0 ? "world_61" : "world_neg61");
    for (int j = 0; j < 60; ++j) cycle(3);
    assert(!guard.aim_live);
    const float held = plan.yaw_ref;
    vision(0xec, AUTO_AIM, 0, sign * 61.0f);
    cycle(3);
    assert(guard.aim_live && !gimbal_cmd_send.tracking_weight);
    NEAR(plan.yaw_ref, held, 0.00001f);
    NEAR(tx_yaw(), sign * 61, 0.04f);
    /* A later re-home changes the IMU heading, never the world origin. */
    start_home(e + 550);
    imu.YawTotalAngle = 37.0f + sign * 20.0f;
    sensed_small = sign * 41.0f;
    yaw_input(e + 320, 3, 2);
    yaw_input(e + 120, 3, 2);
    NEAR(yaw_world.origin_deg, 37, 0.0001f);
    NEAR(tx_yaw(), sign * 61, 0.04f);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    RobotCMDInit();
    GimbalInit();
    ShootInit();
    if (!strcmp(argv[1],"world") || !strcmp(argv[1],"worldneg")) {
        world_test(!strcmp(argv[1],"world") ? 1 : -1);
        return 0;
    }
    if (!strcmp(argv[1],"no_fire")) { imu.YawTotalAngle = 30; sensed_pitch = 8; }
    remote(2,2,0);
    tick();
    for(int i=0;i<120;i++) cycle(2);
    assert(guard.source == CMD_MANUAL);
    if (!strcmp(argv[1],"held")) {
        pitch_motor->motor_controller.speed_PID.Iout = 1200;
        cycle(2); report_edge("manual_I1200");
        int before = sample[1][2];
        cycle(3); report_edge("enter_wait");
        assert(!guard.aim_live && sample[0][2] == before && sample[1][2] == before);
        vision(0xec,AUTO_AIM,10,90);
        cycle(3); report_edge("first_ec");
        assert(guard.aim_live && sample[0][2] == before && sample[1][2] == before);
        NEAR(pitch_motor->motor_controller.speed_PID.Iout, 1200, 0.01f);
        for(int i=0;i<120;i++) {
            if (i%8 == 0) vision(0xec,AUTO_AIM,10,90);
            cycle(3);
            if(i==0 || i==49 || i==99) report_edge(i==0?"next_ec":i==49?"ramp_100ms":"ramp_200ms");
        }
        cycle(2); report_edge("exit_to_manual");
    } else if (!strcmp(argv[1],"loss")) {
        cycle(3);
        float rate_before_loss = 0.0f;
        for(int i=0;i<=350;i++) {
            if(i<=300 && i%10==0) vision(0xec,AUTO_AIM,14,150);
            /* Feedback fixture with finite tracking error, not a mechanical simulation. */
            imu.YawTotalAngle = fmaxf(0, YP_DEG(plan.big_ref)-1);
            imu.Gyro[2] = plan.big_rate;
            sensed_small = fmaxf(0, YP_DEG(plan.small_ref)-2);
            sensed_pitch = fmaxf(0, YP_DEG(plan.pitch_ref)-1);
            cycle(3);
            if (i==349) {
                assert(guard.aim_live);
                rate_before_loss = plan.big_rate;
                /* The base approaches the moving reference from behind. */
                assert(rate_before_loss > YP_RAD(55) && rate_before_loss <= YP_YAW_RATE);
                assert(plan.big_ref < plan.yaw_ref);
            }
            if (i==350) {
                assert(!guard.aim_live);
                NEAR(plan.big_rate, rate_before_loss - YP_BIG_ACCEL * CONTROL_DT, 1e-6f);
            }
            if(i==300 || i==349 || i==350) report_edge(i==300?"last_ec":i==349?"age_98ms":"age_100ms");
        }
        cycle(3); report_edge("hold");
        vision(0xec,AUTO_AIM,-10,-90);
        cycle(3); report_edge("reacquire");
        assert(guard.aim_live && gimbal_cmd_send.tracking_weight == 0);
        NEAR(plan.big_rate, rate_before_loss - 3 * YP_BIG_ACCEL * CONTROL_DT, 1e-6f);
        cycle(3); report_edge("reacquire_next");
    } else if (!strcmp(argv[1],"no_fire")) {
        cycle(3);
        vision(0xec,AUTO_AIM,8,0);
        cycle(3); report_edge("tracking_30_8");
        for(int i=0;i<100;i++){
            if(i%10==0) vision(0xec,NO_FIRE,0,0);
            cycle(3);
        }
        report_edge("mode0_zero_200ms");
        assert(!guard.aim_live);
        NEAR(YP_DEG(plan.yaw_ref), 30, 0.05f);
        NEAR(YP_DEG(plan.pitch_ref), 8, 0.05f);
    } else if (!strcmp(argv[1],"race")) {
        vision(0xec,AUTO_AIM,8,45);
        cycle(2);
        for(int i=0;i<49;i++) cycle(2);
        vision(0xec,AUTO_AIM,-12,88);
        cycle(3); report_edge("gap_and_switch");
        cycle(3); report_edge("no_post_switch_frame");
        assert(!guard.aim_live);
        NEAR(YP_DEG(target.yaw), 0, 0.05f);
    } else if (!strcmp(argv[1],"wrap") || !strcmp(argv[1],"wrapneg")) {
        const int sign = !strcmp(argv[1],"wrap") ? 1 : -1;
        yaw_input(YAW_CHASSIS_ALIGN_ECD,2,2);
        imu.YawTotalAngle = sign * 179;
        yaw_input(YAW_CHASSIS_ALIGN_ECD,3,2);
        NEAR(tx_yaw(), sign * 179, 0.04f);
        cycle(3);
        vision(0xec,AUTO_AIM,0,-sign * 179);
        cycle(3); report_edge(VISION_YAW_WRAPPED ? "nearest_turn" : "explicit_turns");
        NEAR(YP_DEG(target.yaw), sign * (VISION_YAW_WRAPPED ? 181 : -179), 0.001f);
        if (VISION_YAW_WRAPPED) {
            for (int i = 0; i < 160; ++i) {
                if (i % 10 == 0) vision(0xec,AUTO_AIM,0,-sign * 179);
                sensed_small = YP_DEG(plan.small_ref);
                cycle(3);
                NEAR(YP_DEG(plan.big_ref), sign * 179, 0.001f);
            }
            NEAR(tx_yaw(), sign * 181, 0.04f);
            vision(0xec,AUTO_AIM,0,sign * 179);
            cycle(3);
            NEAR(YP_DEG(target.yaw), sign * 179, 0.001f);
            for (int i = 0; i < 55; ++i) cycle(3);
            assert(!guard.aim_live);
            vision(0xec,AUTO_AIM,0,-sign * 178);
            const float held = plan.yaw_ref;
            cycle(3);
            NEAR(YP_DEG(target.yaw), sign * 182, 0.001f);
            NEAR(plan.yaw_ref, held, 0.00001f);
        }
    } else if (!strcmp(argv[1],"clip")) {
        cycle(3);
        int entered = 0;
        for(int i=0;i<1700;i++){
            if(i%10==0)vision(0xec,AUTO_AIM,0,VISION_YAW_WRAPPED ? 170 : 210);
            imu.Gyro[2] = YP_RAD(40);
            imu.YawTotalAngle = fmaxf(0, i*0.080f - 10);
            sensed_small = YP_DEG(plan.small_ref);
            int old = plan.small_limited;
            int raw = sample[1][1];
            float ff = plan.small_ff;
            cycle(3);
            if (i>700 && !old && plan.small_limited) {
                report_edge("clip_enter");
                assert(ff == 0 && plan.small_ff == 0);
                assert(fabsf((float)(sample[0][1]-raw)) < 100);
                entered = 1;
                break;
            }
            if(i>700 && !plan.small_limited && YP_DEG(plan.small_ref)>54.93f)report_edge("clip_before");
        }
        assert(entered);
    } else { assert(0); }
    return 0;
}
