#include "robot_cmd.h"
#include "robot_def.h"
#include "command_guard.h"
#include "yaw_home.h"
#include "shoot.h"
#include "gimbal_calibration.h"
#include "gimbal.h"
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
static YawHome yaw_home;
static YawPitchState plan;
static YawPitchTarget target;
/* Only the vision interface uses this origin. The planner, IMU and LK
 * controller stay in the same continuous IMU coordinates for the whole run. */
static struct {
    float origin_deg, yaw_deg;
    uint8_t ready;
} yaw_world;
static uint8_t vision_feedback_ready;
static uint32_t previous_cycle, last_aim_seq;
static float transition_time;
static uint8_t clock_started, manual_yaw_active;

/* Keep the first failing cycle after RUN for inspection even if inputs recover. */
static volatile struct {
    uint32_t tick_ms;
    CommandSource source;
    uint8_t rc_ok, feedback_ok, feedback_faults, commit_failed;
    float dt;
    YawHomeFault home_fault;
} last_control_stop;

#ifdef GIMBAL_BOARD
/* Keep a CAN3 failure even when a later unrelated stop replaces last_control_stop. */
static volatile struct {
    Can3Diagnostics bus;
    Can3ControllerState controller;
    uint32_t tick_ms;
} last_can3_stop;
#endif

static void RecordStop(CommandSource source, uint8_t rc_ok, uint8_t feedback_ok,
                       uint8_t commit_failed, float dt)
{
    last_control_stop.source = source;
    last_control_stop.rc_ok = rc_ok;
    last_control_stop.feedback_ok = feedback_ok;
    last_control_stop.feedback_faults = GimbalFeedbackFaults();
    last_control_stop.commit_failed = commit_failed;
    last_control_stop.dt = dt;
    last_control_stop.home_fault = yaw_home.fault;
    last_control_stop.tick_ms = HAL_GetTick();
#ifdef GIMBAL_BOARD
    if (last_control_stop.feedback_faults & GIMBAL_FAULT_LK) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        last_can3_stop.bus = can3_diagnostics;
        last_can3_stop.tick_ms = HAL_GetTick();
        __set_PRIMASK(mask);
        last_can3_stop.controller = CAN3ReadFaultState();
    }
#endif
}

void RobotCMDInit(void)
{
    RemoteControlInit(&huart5);
    VisionInit(&huart1);
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s conf = {
        .can_config = { .can_handle = &hcan3, .tx_id = CAN3_LINK_TX_ID, .rx_id = CAN3_LINK_RX_ID },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s)
    };
    cmd_can_comm = CANCommInit(&conf);
#else
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
#endif
    guard = (CommandGuard){0};
    yaw_home = (YawHome){0};
    yaw_world.ready = vision_feedback_ready = 0;
    yaw_world.origin_deg = yaw_world.yaw_deg = 0.0f;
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
    const float x = 800.0f * stick(rc->rc.rocker_l1, 10);
    const float y = 800.0f * stick(rc->rc.rocker_l_, 10);
    if (guard.source == CMD_YAW_HOME) {
        /* Keep the sticks in the chassis frame while the large yaw axis turns. */
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_send.vx = x;
        chassis_cmd_send.vy = -y;
        return;
    }
    const uint8_t spin = rc->rc.switch_left == 1;
    const float angle = chassis_cmd_send.offset_angle;
    chassis_cmd_send.chassis_mode = spin ? CHASSIS_ROTATE : CHASSIS_FOLLOW_GIMBAL_YAW;
    ChassisVector(x, y, spin ? -(angle + 18.0f) : angle);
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
    const uint8_t homing = guard.source == CMD_YAW_HOME;
    const uint8_t handoff = old_source == CMD_YAW_HOME && guard.source == CMD_MANUAL;
    float pitch_stick = 0.0f;
    YawPitchMode mode = YP_HOLD;
    if ((changed && !handoff) || (had_aim && !guard.aim_live)) {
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
    if (guard.source == CMD_MANUAL || homing) {
        /* Anchor one last time at handoff. Preserve the GM targets, including any
         * tracking error, instead of snapping them back to the measured angles. */
        if (homing || handoff) {
            mode = YP_HOME;
            target.yaw = m.big + plan.small_ref;
        }
        if (!changed || handoff) {
            const float yaw_stick = stick(rc->rc.rocker_r_, 20);
            if (yaw_stick != 0.0f) {
                if (!homing) {
                    /* 回中途中重新拨杆时先平滑制动大轴，恢复小轴优先。 */
                    if (!manual_yaw_active && plan.recenter) YawPitchBeginHold(&plan, m);
                    if (!handoff) mode = YP_MANUAL;
                }
                /* 回正时只记住拨过杆，到位并交接后再接回相对偏角。 */
                manual_yaw_active = 1;
                /* 从上拍已下发的总角积分。大轴滞后时不在小轴行程外积压指令。 */
                const float from = homing || handoff ? target.yaw : plan.yaw_ref;
                target.yaw = YawPitchClamp(from - yaw_stick * YP_YAW_RATE * dt,
                                           m.big - YP_SMALL_RANGE, m.big + YP_SMALL_RANGE);
            } else if ((manual_yaw_active || plan.recenter) && !homing && !handoff) {
                /* 小幅拨杆也可回中。总角保持不随实测小轴偏差漂移。 */
                if (manual_yaw_active) target.yaw = plan.yaw_ref;
                manual_yaw_active = 0;
                mode = YP_RECENTER;
            }
            pitch_stick = stick(rc->rc.rocker_r1, 20);
        }
        gimbal_cmd_send.gimbal_mode = homing ? GIMBAL_YAW_HOME : GIMBAL_GYRO_MODE;
    } else {
        if (guard.aim_live && (!had_aim || seq != last_aim_seq)) {
            /* EC yaw is an absolute world direction. Convert it exactly once.
             * On acquisition choose the turn nearest the measured line of sight. */
            float yaw = YP_RAD(v->yaw + yaw_world.origin_deg);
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
    if (pitch_stick != 0.0f)
        step.pitch = ReachablePitchRad(plan.pitch_ref + pitch_stick * YP_PITCH_RATE * dt);
    step.pitch = PitchApproach(plan.pitch_ref, step.pitch, dt);
    /* 仅拨俯仰杆时 Yaw 可能仍在保持或回中。回正交接和越界恢复不附加速度。 */
    plan.manual_pitch = guard.source == CMD_MANUAL && !handoff && pitch_stick != 0.0f &&
                        fabsf(plan.pitch_ref) <= YP_PITCH_RANGE;
    if (!YawPitchStep(&plan, m, step, mode, dt))
        return 0;
    /* 手动只锁存本拍实际下发的规划角。松杆后不追赶端点减速前的剩余目标，
     * 也不把负载引起的下垂反馈写回目标。工作区外仍限速返回最近边界。 */
    if (pitch_stick != 0.0f) target.pitch = ReachablePitchRad(plan.pitch_ref);

    /* 大轴首拍即分配最终补角。小轴前馈在限幅时关闭。 */
    gimbal_cmd_send.big_yaw = YP_DEG(plan.big_ref);
    gimbal_cmd_send.small_yaw = SmallMotorDeg(YP_DEG(plan.small_ref));
    gimbal_cmd_send.pitch = PitchMotorDeg(YP_DEG(plan.pitch_ref));
    gimbal_cmd_send.big_ff_rad_s = homing ? YP_RAD(yaw_home.speed_dps) : plan.big_rate;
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
    in.aim_valid = yaw_world.ready && vs.target_valid;
    in.nav_valid = vs.nav_valid;
    in.aim_seq = vs.aim_seq;
    in.nav_seq = vs.nav_seq;
    in.feedback_ok = SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data) && gimbal_fetch_data.feedback_valid;
    float dt = DWT_GetDeltaT(&previous_cycle);
    if (!clock_started) { dt = CONTROL_DT; clock_started = 1; }
    if (!(dt > 0.0f && dt < 0.010f)) in.feedback_ok = 0;

    const CommandSource old_source = guard.source;
    const uint8_t had_aim = guard.aim_live;
    const Gimbal_Upload_Data_s *f = &gimbal_fetch_data;
    const float offset = in.feedback_ok ?
        remainderf(f->yaw_motor_single_round_angle - LK_ALIGN_DEG, 360.0f) : NAN;
    const uint8_t starting = old_source == CMD_STOP || old_source == CMD_YAW_HOME || in.left == 2;
    const uint8_t sticks_neutral = fabsf((float)rc.rc.rocker_l1) < 10 && fabsf((float)rc.rc.rocker_l_) < 10 &&
                                   fabsf((float)rc.rc.rocker_r1) < 20 && fabsf((float)rc.rc.rocker_r_) < 20;
    if (!starting || YawStartStep(&yaw_home, in.rc_ok && in.feedback_ok, in.left, in.right,
                                  sticks_neutral, fabsf((float)in.dial) < 20, offset,
                                  fmaxf(fabsf(f->big_yaw_spd), fabsf(f->big_yaw_output_spd)), dt)) {
        /* Only successful completion of an active, acknowledged home can
         * transfer to manual. A held switch after a fault cannot do this. */
        if (old_source == CMD_YAW_HOME && yaw_home.phase == HOME_COMPLETE)
            guard.armed = 1;
        CommandGuardStep(&guard, &in);
    } else {
        guard = (CommandGuard){.source = yaw_home.phase == HOME_MOVING ? CMD_YAW_HOME : CMD_STOP};
    }
    if (!ShootFeedbackReady()) guard.shoot_enabled = guard.dial_ready = 0;

    /* 先生成明确的停车帧，任何失效分支都不能沿用旧速度或发射状态。 */
    chassis_cmd_send = (Chassis_Ctrl_Cmd_s){0};
    gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
    shoot_cmd_send = (Shoot_Ctrl_Cmd_s){0};
    YawPitchFeedback m = {
        .big = YP_RAD(f->gimbal_imu_data.YawTotalAngle),
        .small = YP_RAD(f->small_yaw_totalangle - SMALL_ZERO_DEG),
        .pitch = YP_RAD(PitchOutputDeg(f->pitch_totalangle)),
        .big_rate = f->big_yaw_spd
    };
    vision_feedback_ready = in.feedback_ok;
    if (guard.source != CMD_STOP) {
        if (UpdateGimbal(m, &rc, &vision, in.aim_seq, old_source, had_aim, dt)) {
            chassis_cmd_send.offset_angle = offset;
            chassis_cmd_send.gimbal_yaw_spd = m.big_rate;
            if (guard.source == CMD_VISION) NavigationDrive(&vision);
            else ManualDrive(&rc);
            if (guard.source != CMD_YAW_HOME) UpdateShoot(vs.fire_permitted);
        } else {
            if (guard.source == CMD_YAW_HOME) YawHomeAbort(&yaw_home, HOME_INPUT_LOSS);
            guard = (CommandGuard){0};
            gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
        }
    }
    if (old_source != CMD_STOP && guard.source == CMD_STOP && (!in.rc_ok || in.left != 2))
        RecordStop(old_source, in.rc_ok, in.feedback_ok, 0, dt);
    PubPushMessage(gimbal_cmd_pub, &gimbal_cmd_send);
}

/* An axis can time out between sampling and committing the motor references. */
void RobotCMDCommit(uint8_t gimbal_ok)
{
    if (!gimbal_ok) {
        if (yaw_home.phase == HOME_MOVING || yaw_home.phase == HOME_READY)
            YawHomeAbort(&yaw_home, HOME_INPUT_LOSS);
        if (guard.source != CMD_STOP)
            RecordStop(guard.source, 1, 1, 1, gimbal_cmd_send.control_dt);
        guard = (CommandGuard){0};
        chassis_cmd_send = (Chassis_Ctrl_Cmd_s){0};
        shoot_cmd_send = (Shoot_Ctrl_Cmd_s){0};
        gimbal_cmd_send = (Gimbal_Ctrl_Cmd_s){0};
    } else if (vision_feedback_ready) {
        const Gimbal_Upload_Data_s *f = &gimbal_fetch_data;
        /* Both a completed home and a start already aligned enter a normal
         * mode through the startup guard. Never latch on a failed commit.
         * Preserve the actual small-axis offset, including manual motion
         * during homing. STOP and later homes must not move this origin. */
        if (!yaw_world.ready && (guard.source == CMD_MANUAL || guard.source == CMD_VISION)) {
            yaw_world.origin_deg = f->gimbal_imu_data.YawTotalAngle;
            yaw_world.ready = 1;
        }
        if (yaw_world.ready) {
            yaw_world.yaw_deg = (f->gimbal_imu_data.YawTotalAngle - yaw_world.origin_deg)
                              + (f->small_yaw_totalangle - SMALL_ZERO_DEG);
            VisionSet(0, yaw_world.yaw_deg, PitchOutputDeg(f->pitch_totalangle));
            VisionSend();
        }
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
