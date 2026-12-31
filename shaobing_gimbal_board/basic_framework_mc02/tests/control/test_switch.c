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
    assert(sample[0][2] > 0 && sample[1][2] > 0);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    RobotCMDInit();
    GimbalInit();
    ShootInit();
    if (!strcmp(argv[1],"wrap")) imu.YawTotalAngle = 179;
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
        for(int i=0;i<=350;i++) {
            if(i<=300 && i%10==0) vision(0xec,AUTO_AIM,14,150);
            /* Feedback fixture with finite tracking error, not a mechanical simulation. */
            imu.YawTotalAngle = fmaxf(0, YP_DEG(plan.big_ref)-1);
            imu.Gyro[2] = plan.big_rate;
            sensed_small = fmaxf(0, YP_DEG(plan.small_ref)-2);
            sensed_pitch = fmaxf(0, YP_DEG(plan.pitch_ref)-1);
            cycle(3);
            if (i==349) assert(guard.aim_live);
            if (i==350) {
                assert(!guard.aim_live);
                NEAR(YP_DEG(plan.big_rate), 44.82f, 0.001f);
            }
            if(i==300 || i==349 || i==350) report_edge(i==300?"last_ec":i==349?"age_98ms":"age_100ms");
        }
        cycle(3); report_edge("hold");
        vision(0xec,AUTO_AIM,-10,-90);
        cycle(3); report_edge("reacquire");
        assert(guard.aim_live && gimbal_cmd_send.tracking_weight == 0);
        NEAR(YP_DEG(plan.big_rate), 44.46f, 0.001f);
        cycle(3); report_edge("reacquire_next");
    } else if (!strcmp(argv[1],"no_fire")) {
        cycle(3);
        vision(0xec,AUTO_AIM,8,30);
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
    } else if (!strcmp(argv[1],"wrap")) {
        cycle(3);
        vision(0xec,AUTO_AIM,0,-179);
        cycle(3); report_edge(VISION_YAW_WRAPPED ? "wrapped_179_to_minus179" : "continuous_179_to_minus179");
        NEAR(YP_DEG(target.yaw), VISION_YAW_WRAPPED ? 181 : -179, 0.001f);
    } else if (!strcmp(argv[1],"clip")) {
        cycle(3);
        int entered = 0;
        for(int i=0;i<1700;i++){
            if(i%10==0)vision(0xec,AUTO_AIM,0,210);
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
