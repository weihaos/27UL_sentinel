#include "robot_cmd.h"
#include "robot_def.h"
#include "command_guard.h"
#include "shoot.h"
#include "gimbal_calibration.h"
#include "message_center.h"
#include "can_comm.h"
#include "remote_control.h"
#include "master_process.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"
#include "usart.h"
#include <math.h>

#define MPS2DPS 955.0f
#define NAV_MAX_MPS 3.0f  /* Commissioning bound for the unchecksummed ED stream. */
#define LK_ALIGN_DEG (YAW_CHASSIS_ALIGN_ECD * (360.0f / 65536.0f))
#define CONTROL_DT 0.002f

#ifdef GIMBAL_BOARD
static CANCommInstance *cmd_can_comm;
_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) == 29 && sizeof(Chassis_Upload_Data_s) == 7,
               "Board CAN wire layout changed");
#else
static Publisher_t *chassis_cmd_pub;
#endif
static Publisher_t *gimbal_cmd_pub, *shoot_cmd_pub;
static Subscriber_t *gimbal_feed_sub;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;

static CommandGuard guard;
static YawPitchState plan;
static YawPitchTarget target;
static uint32_t previous_cycle, last_aim_seq;
static float transition_time;
static uint8_t clock_started, manual_yaw_active;

void RobotCMDInit(void)
{
    RemoteControlInit(&huart5);
    VisionInit(&huart1);
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s conf = {
        .can_config = { .can_handle = &hcan3, .tx_id = 0x312, .rx_id = 0x311 },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s)
    };
    cmd_can_comm = CANCommInit(&conf);
#else
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
#endif
    guard = (CommandGuard){0};
    clock_started = 0;
}

static float stick(int16_t v, int16_t deadband)
{
    if (v > -deadband && v < deadband) return 0.0f;
    return YawPitchClamp(v / 660.0f, -1.0f, 1.0f);
}

/* 保留底盘原有左右轴符号和自旋补偿。只变换一次，跟随偏角仅使用大轴编码器。 */
static void ChassisVector(float x, float y, float angle_deg)
{
    const float c = cosf(YP_RAD(angle_deg)), s = sinf(YP_RAD(angle_deg));
    chassis_cmd_send.vx = x * c + y * s;
    chassis_cmd_send.vy = x * s - y * c;
}

static void ManualDrive(const RC_ctrl_t *rc)
{
    const uint8_t spin = rc->rc.switch_left == 1;
    const float angle = chassis_cmd_send.offset_angle;
    chassis_cmd_send.chassis_mode = spin ? CHASSIS_ROTATE : CHASSIS_FOLLOW_GIMBAL_YAW;
    ChassisVector(800.0f * stick(rc->rc.rocker_l1, 10), 800.0f * stick(rc->rc.rocker_l_, 10),
                  spin ? -(angle + 18.0f) : angle);
    chassis_cmd_send.vx = YawPitchClamp(chassis_cmd_send.vx, -800.0f, 800.0f);
    chassis_cmd_send.vy = YawPitchClamp(chassis_cmd_send.vy, -800.0f, 800.0f);
}

static void NavigationDrive(const Vision_Recv_s *v)
{
    const float x = v->vel_x * MPS2DPS, y = v->vel_y * MPS2DPS;
    /* 角速度仍由下板按模式生成。未定义的模式不继承上一条速度。 */
    if (!guard.nav_live || !isfinite(x) || !isfinite(y) ||
        v->vel_x * v->vel_x + v->vel_y * v->vel_y > NAV_MAX_MPS * NAV_MAX_MPS) return;
    switch (v->Chassis_Mode) {
    case 1:
        chassis_cmd_send.vx = x;
        chassis_cmd_send.vy = y;
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        break;
    case 2:
        ChassisVector(x, y, chassis_cmd_send.offset_angle);
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        break;
    case 4:
        ChassisVector(x, y, -chassis_cmd_send.offset_angle);
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        break;
    default:
        break;
    }
}

/* 空窗期只锁存一次实测姿态。运行中的切换不取消轨迹速度，也不清速度环支撑积分。 */
static uint8_t UpdateGimbal(YawPitchFeedback m, const RC_ctrl_t *rc, const Vision_Recv_s *v,
                            uint32_t seq, CommandSource old_source, uint8_t had_aim, float dt)
{
    const uint8_t changed = guard.source != old_source;
    YawPitchMode mode = YP_HOLD;
    if (changed || (had_aim && !guard.aim_live)) {
        if (old_source == CMD_STOP) {
            YawPitchReset(&plan, m);
            gimbal_cmd_send.clear_pid = 1;
        } else {
            YawPitchBeginHold(&plan, m);
        }
        target = (YawPitchTarget){ .yaw = m.big + m.small, .pitch = ReachablePitchRad(m.pitch) };
        manual_yaw_active = 0;
    }
    if (!guard.aim_live || !had_aim) transition_time = 0.0f;
    if (guard.aim_live) {
        /* 接管仅渐入新目标的斜坡速度，位置增益、角速度反馈及俯仰支撑保持连续。 */
        const float t = transition_time / CV_TRANSITION_S;
        gimbal_cmd_send.tracking_weight = t * t * (3.0f - 2.0f * t);
        transition_time = fminf(CV_TRANSITION_S, transition_time + dt);
        mode = YP_VISION;
    }
    if (guard.source == CMD_MANUAL) {
        if (!changed) {
            float yaw_stick = stick(rc->rc.rocker_r_, 20);
            if (yaw_stick != 0.0f) manual_yaw_active = 1;
            target.yaw -= yaw_stick * YP_YAW_RATE * dt;
            const float pitch_stick = stick(rc->rc.rocker_r1, 20);
            /* 端点减速时从当前规划角积分，避免手动目标积累造成回杆延迟。 */
            if (pitch_stick != 0.0f)
                target.pitch = ReachablePitchRad(plan.pitch_ref + pitch_stick * YP_PITCH_RATE * dt);
        }
        if (manual_yaw_active) mode = YP_MANUAL;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    } else {
        if (guard.aim_live && (!had_aim || seq != last_aim_seq)) {
            /* EC 为绝对输出角（度）。同一帧只锁存一次，不累加视觉误差。 */
            float yaw = YP_RAD(v->yaw);
#if VISION_YAW_WRAPPED
            yaw = YawPitchUnwrap(yaw, had_aim ? target.yaw : m.big + m.small);
#endif
            target = (YawPitchTarget){ .yaw = yaw, .pitch = ReachablePitchRad(YP_RAD(v->pitch)) };
            last_aim_seq = seq;
        }
        gimbal_cmd_send.gimbal_mode = GIMBAL_AIM_MODE;
    }

    plan.command_weight = guard.aim_live ? gimbal_cmd_send.tracking_weight : 1.0f;
    YawPitchTarget step = target;
    step.pitch = PitchApproach(plan.pitch_ref, target.pitch, dt);
    if (!YawPitchStep(&plan, m, step, mode, dt))
        return 0;

    /* 大轴首拍即分配最终补角。小轴前馈在限幅时关闭。 */
    gimbal_cmd_send.big_yaw = YP_DEG(plan.big_ref);
    gimbal_cmd_send.small_yaw = SmallMotorDeg(YP_DEG(plan.small_ref));
    gimbal_cmd_send.pitch = PitchMotorDeg(YP_DEG(plan.pitch_ref));
    gimbal_cmd_send.big_ff_rad_s = plan.big_rate;
    gimbal_cmd_send.small_ff_deg_s = YP_DEG(plan.small_ff);
    gimbal_cmd_send.pitch_ff_deg_s = YP_DEG(plan.pitch_track_rate) * PITCH_MOTOR_PER_OUTPUT;
    gimbal_cmd_send.control_dt = dt;
    return 1;
}

static void UpdateShoot(uint8_t permitted)
{
    /* 每拍从禁用开始。仅本拍有效的视觉许可可申请自动动作。 */
    if (!guard.shoot_enabled) return;
    if (guard.source == CMD_VISION &&
        (!guard.aim_live || !permitted || gimbal_cmd_send.tracking_weight < 1.0f))
        return;
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_ON;
    shoot_cmd_send.bullet_speed = SMALL_AMU_15;
    shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    shoot_cmd_send.shoot_rate = 4;
}

void RobotCMDTask(void)
{
    RC_ctrl_t rc = {0};
    Vision_Recv_s vision = {0};
    CommandInputs in = {0};
    in.rc_ok = RemoteControlGetSnapshot(&rc);
    in.left = rc.rc.switch_left;
    in.right = rc.rc.switch_right;
    in.dial = rc.rc.dial;
    const VisionStatus vs = VisionGetControlSnapshot(&vision);
    in.aim_valid = vs.target_valid;
    in.nav_valid = vs.nav_valid;
    in.aim_seq = vs.aim_seq;
    in.nav_seq = vs.nav_seq;
    in.feedback_ok = SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data) && gimbal_fetch_data.feedback_valid;
    float dt = DWT_GetDeltaT(&previous_cycle);
    if (!clock_started) { dt = CONTROL_DT; clock_started = 1; }
    if (!(dt > 0.0f && dt < 0.010f)) in.feedback_ok = 0;

    const CommandSource old_source = guard.source;
    const uint8_t had_aim = guard.aim_live;
    CommandGuardStep(&guard, &in);
    if (!ShootFeedbackReady()) guard.shoot_enabled = guard.dial_ready = 0;

    /* 先生成明确的停车帧，任何失效分支都不能沿用旧速度或发射状态。 */
    chassis_cmd_send = (Chassis_Ctrl_Cmd_s){0};
    gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
    shoot_cmd_send = (Shoot_Ctrl_Cmd_s){0};
    const Gimbal_Upload_Data_s *f = &gimbal_fetch_data;
    YawPitchFeedback m = {
        .big = YP_RAD(f->gimbal_imu_data.YawTotalAngle),
        .small = YP_RAD(f->small_yaw_totalangle - SMALL_ZERO_DEG),
        .pitch = YP_RAD(PitchOutputDeg(f->pitch_totalangle)),
        .big_rate = f->big_yaw_spd
    };
    if (in.feedback_ok) VisionSet(0, YP_DEG(m.big + m.small), YP_DEG(m.pitch));
    if (guard.source != CMD_STOP) {
        if (UpdateGimbal(m, &rc, &vision, in.aim_seq, old_source, had_aim, dt)) {
            chassis_cmd_send.offset_angle = remainderf(f->yaw_motor_single_round_angle - LK_ALIGN_DEG, 360.0f);
            chassis_cmd_send.gimbal_yaw_spd = m.big_rate;
            if (guard.source == CMD_MANUAL) ManualDrive(&rc);
            else NavigationDrive(&vision);
            UpdateShoot(vs.fire_permitted);
        } else {
            guard = (CommandGuard){0};
            gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
        }
    }
    PubPushMessage(gimbal_cmd_pub, &gimbal_cmd_send);
}

/* An axis can time out between sampling and committing the motor references. */
void RobotCMDCommit(uint8_t gimbal_ok)
{
    if (!gimbal_ok) {
        guard = (CommandGuard){0};
        chassis_cmd_send = (Chassis_Ctrl_Cmd_s){0};
        shoot_cmd_send = (Shoot_Ctrl_Cmd_s){0};
        gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
    } else {
        VisionSend();
    }
    PubPushMessage(shoot_cmd_pub, &shoot_cmd_send);
}

void RobotCMDSend(void)
{
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (uint8_t *)&chassis_cmd_send);
#else
    PubPushMessage(chassis_cmd_pub, &chassis_cmd_send);
#endif
    USART_Vofa_Justfloat_Transmit(YP_DEG(target.yaw),
        gimbal_fetch_data.gimbal_imu_data.YawTotalAngle + gimbal_fetch_data.small_yaw_totalangle - SMALL_ZERO_DEG,
        gimbal_cmd_send.big_yaw, gimbal_fetch_data.gimbal_imu_data.YawTotalAngle,
        gimbal_cmd_send.small_yaw - SMALL_ZERO_DEG, gimbal_fetch_data.small_yaw_totalangle - SMALL_ZERO_DEG,
        PitchOutputDeg(gimbal_fetch_data.pitch_totalangle));
}
