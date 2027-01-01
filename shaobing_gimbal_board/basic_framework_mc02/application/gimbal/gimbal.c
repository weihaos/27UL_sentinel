#include "gimbal.h"
#include "gimbal_calibration.h"
#include "yaw_home.h"
#include "robot_def.h"
#include "message_center.h"
#include "LK6010.h"
#include "dji_motor.h"
#include "FreeRTOS.h"
#include "task.h"

static attitude_t *gimba_IMU_data;
static DJIMotorInstance *pitch_motor, *small_yaw_motor;
static LKMotorInstance *big_yaw_motor;
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static float big_ff_rad_s, small_ff_deg_s, pitch_ff_deg_s, pitch_hold_raw;
static BigYawDamping big_yaw_damping;
static float big_yaw_damping_raw;
static float pitch_friction_raw, pitch_recovery_raw, pitch_drive_ff_raw;
static float pitch_sample_dps;
static PitchRecovery pitch_recovery;
static uint8_t feedback_faults;

/* 手动、保持和视觉共用位置 P、速度 PI。LK 速度为 rad/s，GM 为 deg/s。 */
#define LK_SCALE (1000.0f / (LK_IQ_CMD_MA_PER_RAW * LK_TORQUE_NM_PER_A))
_Static_assert(BIG_YAW_CURRENT_LIMIT_RAW > 0 && BIG_YAW_CURRENT_LIMIT_RAW <= I_MAX,
               "MG6010 current limit outside 0x280 command range");
_Static_assert(BIG_YAW_SPEED_I_LIMIT_RAW >= 0 && BIG_YAW_SPEED_I_LIMIT_RAW <= BIG_YAW_CURRENT_LIMIT_RAW,
               "Invalid MG6010 integral limit");
_Static_assert(BIG_YAW_HOME_I_LIMIT_RAW >= 0 && BIG_YAW_HOME_I_LIMIT_RAW <= BIG_YAW_CURRENT_LIMIT_RAW,
               "Invalid MG6010 homing integral limit");
_Static_assert(PITCH_SPEED_I_LIMIT_RAW > 0 && PITCH_SPEED_I_LIMIT_RAW <= GM6020_VOLTAGE_CMD_MAX,
               "Invalid pitch speed integral limit");
_Static_assert(SMALL_YAW_SPEED_I_LIMIT_RAW > 0 && SMALL_YAW_SPEED_I_LIMIT_RAW <= GM6020_VOLTAGE_CMD_MAX,
               "Invalid small yaw speed integral limit");
#define GM_SCALE GM_SPEED_SCALE(GM6020_VOLTAGE_CMD_MAX)
#define PID_FLAGS (PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement)

void GimbalInit(void)
{
    gimba_IMU_data = INS_Init();
    Motor_Init_Config_s big = {
        .can_init_config = { .can_handle = &hcan3, .tx_id = 2 },
        .controller_param_init_config = {
            .angle_PID = { .Kp = YP_RAD(BIG_YAW_ANGLE_KP), .MaxOut = BIG_YAW_RATE_LIMIT_RAD_S, .Improve = PID_FLAGS },
            .speed_PID = { .Kp = BIG_YAW_SPEED_KP * LK_SCALE, .Ki = BIG_YAW_SPEED_KI * LK_SCALE,
                           .IntegralLimit = BIG_YAW_SPEED_I_LIMIT_RAW, .MaxOut = BIG_YAW_CURRENT_LIMIT_RAW,
                           .Improve = PID_FLAGS },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
            .speed_feedforward_ptr = &big_ff_rad_s,
            .current_feedforward_ptr = &big_yaw_damping_raw
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            /* 原车 LK 安装方向与 IMU 相反。仅在 LK 驱动发出电流前取反一次。 */
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD
        },
        .motor_type = LK6010
    };
    Motor_Init_Config_s small = {
        .can_init_config = { .can_handle = &hcan1, .tx_id = 1 },
        .controller_param_init_config = {
            .angle_PID = { .Kp = 6.0f, .MaxOut = SMALL_YAW_RATE_LIMIT_DPS, .Improve = PID_FLAGS },
            .speed_PID = { .Kp = 1.5f * GM_SCALE, .Ki = 9.0f * GM_SCALE,
                           .IntegralLimit = SMALL_YAW_SPEED_I_LIMIT_RAW,
                           .MaxOut = GM6020_VOLTAGE_CMD_MAX, .Improve = PID_FLAGS },
            .speed_feedforward_ptr = &small_ff_deg_s
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, .feedforward_flag = SPEED_FEEDFORWARD
        },
        .motor_type = GM6020
    };
    Motor_Init_Config_s pitch = {
        .can_init_config = { .can_handle = &hcan2, .tx_id = 1 },
        .controller_param_init_config = {
            .angle_PID = { .Kp = PITCH_ANGLE_KP, .MaxOut = PITCH_RATE_LIMIT_DPS, .Improve = PID_FLAGS },
            .speed_PID = { .Kp = PITCH_SPEED_KP * GM_SCALE, .Ki = PITCH_SPEED_KI * GM_SCALE,
                           .IntegralLimit = PITCH_SPEED_I_LIMIT_RAW,
                           .CoefA = PITCH_SPEED_I_FADE_DPS, .CoefB = PITCH_SPEED_I_FULL_DPS,
                           .MaxOut = GM6020_VOLTAGE_CMD_MAX,
                           .Improve = PID_FLAGS | PID_ChangingIntegrationRate },
            .speed_feedforward_ptr = &pitch_ff_deg_s,
            .current_feedforward_ptr = &pitch_drive_ff_raw
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD
        },
        .motor_type = GM6020
    };

    big_yaw_motor = LKMotorInit(&big);
    pitch_motor = DJIMotorInit(&pitch);
    small_yaw_motor = DJIMotorInit(&small);
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* Caller masks interrupts. Consume every latch even if another axis has already failed. */
static uint8_t SensorFaults(void)
{
    uint8_t faults = 0;
    if (LKMotorConsumeFeedbackLoss(big_yaw_motor) || !LKMotorIsOnline(big_yaw_motor))
        faults |= GIMBAL_FAULT_LK;
    if (DJIMotorConsumeFeedbackLoss(small_yaw_motor) || !DJIMotorIsOnline(small_yaw_motor))
        faults |= GIMBAL_FAULT_SMALL;
    if (DJIMotorConsumeFeedbackLoss(pitch_motor) || !DJIMotorIsOnline(pitch_motor))
        faults |= GIMBAL_FAULT_PITCH;
    if (INS_ConsumeYawLoss() || !INS_YawValid()) faults |= GIMBAL_FAULT_IMU;
    return faults;
}

uint8_t GimbalFeedbackFaults(void)
{
    return feedback_faults;
}

/* 同拍先采样再分配。中断屏蔽仅覆盖反馈复制，不包含计算和消息发布。 */
void GimbalSample(void)
{
    Gimbal_Upload_Data_s *f = &gimbal_feedback_data;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    feedback_faults = SensorFaults();
    if (!feedback_faults) {
        f->gimbal_imu_data = *gimba_IMU_data;
        f->yaw_motor_single_round_angle = big_yaw_motor->measure.angle_single_round;
        f->big_yaw_totalangle = big_yaw_motor->measure.total_angle;
        f->small_yaw_totalangle = small_yaw_motor->measure.total_angle;
        f->pitch_totalangle = pitch_motor->measure.total_angle;
        pitch_sample_dps = pitch_motor->measure.speed_aps;
        f->big_yaw_ecd = big_yaw_motor->measure.ecd;
        f->big_yaw_spd = f->gimbal_imu_data.Gyro[2];
        f->big_yaw_relative_spd = big_yaw_motor->measure.speed_rads;
    }
    __set_PRIMASK(mask);
    /* LK 转子速度仅在此换算一次。正常模式阻尼和回正都用输出轴单位。 */
    f->big_yaw_output_spd = f->big_yaw_relative_spd * (1.0f / MG6010_ROTOR_PER_OUTPUT);
    if (!feedback_faults) {
        if (!isfinite(f->gimbal_imu_data.YawTotalAngle) || !isfinite(f->big_yaw_spd) ||
            !isfinite(f->big_yaw_relative_spd) || !isfinite(f->big_yaw_output_spd) ||
            !isfinite(f->yaw_motor_single_round_angle) || !isfinite(f->small_yaw_totalangle) ||
            !isfinite(f->pitch_totalangle) || !isfinite(pitch_sample_dps))
            feedback_faults |= GIMBAL_FAULT_NUMERIC;
        if (fabsf(f->small_yaw_totalangle - SMALL_ZERO_DEG) > SMALL_STOP_DEG)
            feedback_faults |= GIMBAL_FAULT_SMALL_RANGE;
        if (f->pitch_totalangle < PITCH_MOTOR_MIN - PITCH_FEEDBACK_MARGIN_DEG ||
            f->pitch_totalangle > PITCH_MOTOR_MAX + PITCH_FEEDBACK_MARGIN_DEG)
            feedback_faults |= GIMBAL_FAULT_PITCH_RANGE;
    }
    f->feedback_valid = !feedback_faults;
    PubPushMessage(gimbal_pub, f);
}

static void RequestPIDClear(void)
{
    LKMotorRequestPIDClear(big_yaw_motor);
    DJIMotorRequestPIDClear(small_yaw_motor);
    DJIMotorRequestPIDClear(pitch_motor);
}

/* Called under the same critical section as the reference update. Change gains
 * only on mode edges. The motor task clears LK history before using the new loop. */
static void SelectBigYawLoop(uint8_t homing)
{
    const Closeloop_Type_e outer = homing ? SPEED_LOOP : ANGLE_LOOP;
    if (big_yaw_motor->motor_settings.outer_loop_type == outer) return;
    LKMotorRequestPIDClear(big_yaw_motor);
    big_yaw_motor->speed_PID.Kp = (homing ? BIG_YAW_HOME_KP : BIG_YAW_SPEED_KP) * LK_SCALE;
    big_yaw_motor->speed_PID.Ki = (homing ? BIG_YAW_HOME_KI : BIG_YAW_SPEED_KI) * LK_SCALE;
    big_yaw_motor->speed_PID.IntegralLimit = homing ? BIG_YAW_HOME_I_LIMIT_RAW : BIG_YAW_SPEED_I_LIMIT_RAW;
    LKMotorOuterLoop(big_yaw_motor, outer);
}

uint8_t GimbalTask(void)
{
    static float gravity_weight;
    Gimbal_Ctrl_Cmd_s *cmd = &gimbal_cmd_recv;
    uint8_t received = SubGetMessage(gimbal_sub, cmd);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    feedback_faults |= SensorFaults();
    uint8_t ready = !feedback_faults && gimbal_feedback_data.feedback_valid;
    __set_PRIMASK(mask);
    const uint8_t homing = cmd->gimbal_mode == GIMBAL_YAW_HOME;
    if (!received || !ready ||
        (!homing && cmd->gimbal_mode != GIMBAL_GYRO_MODE && cmd->gimbal_mode != GIMBAL_AIM_MODE) ||
        (homing && fabsf(cmd->big_ff_rad_s) > YP_RAD(YAW_HOME_SPEED_DPS)) ||
        !isfinite(cmd->big_yaw) || !isfinite(cmd->small_yaw) || !isfinite(cmd->pitch) ||
        !isfinite(cmd->big_ff_rad_s) || !isfinite(cmd->small_ff_deg_s) || !isfinite(cmd->tracking_weight) ||
        !isfinite(cmd->pitch_ff_deg_s) || !(cmd->control_dt > 0.0f && cmd->control_dt < 0.010f)) {
        taskENTER_CRITICAL();
        LKMotorStop(big_yaw_motor);
        SelectBigYawLoop(0);
        DJIMotorStop(small_yaw_motor);
        DJIMotorStop(pitch_motor);
        big_yaw_damping = (BigYawDamping){0};
        big_yaw_damping_raw = 0.0f;
        gravity_weight = pitch_hold_raw = pitch_ff_deg_s = small_ff_deg_s = big_ff_rad_s = 0.0f;
        pitch_friction_raw = pitch_recovery_raw = pitch_drive_ff_raw = 0.0f;
        pitch_recovery = (PitchRecovery){0};
        taskEXIT_CRITICAL();
        return received && ready && cmd->gimbal_mode == GIMBAL_ZERO_FORCE;
    }

    /* 避免重使能时一拍长周期直接给满支撑。第一拍电机任务仍按停机保护发零。 */
    gravity_weight = fminf(1.0f, gravity_weight + fminf(0.5f, cmd->control_dt / PITCH_SUPPORT_RAMP_S));
    const float pitch_deg = gimbal_feedback_data.pitch_totalangle;
    const float pitch_ref = YawPitchClamp(cmd->pitch, PITCH_MOTOR_MIN, PITCH_MOTOR_MAX);
    const float gravity = gravity_weight * PitchGravityRaw(pitch_deg, GM6020_VOLTAGE_CMD_MAX);
    const float friction = gravity_weight * PitchFrictionRaw(pitch_deg, cmd->pitch_ff_deg_s);
    if (cmd->clear_pid) pitch_recovery = (PitchRecovery){0};
    const float recovery = gravity_weight * PitchRecoveryStep(&pitch_recovery, pitch_deg, pitch_ref,
                                                              pitch_sample_dps, cmd->control_dt);

    /* 同拍 IMU 和 LK 速度来自 GimbalSample。回零只走原速度环。
     * 回零交接后的第一拍用当前残差初始化，不叠加上次的制动力。 */
    if (homing || cmd->clear_pid) big_yaw_damping = (BigYawDamping){0};
    const float damping = homing ? 0.0f :
        BigYawDampingStep(&big_yaw_damping, gimbal_feedback_data.big_yaw_spd,
                         gimbal_feedback_data.big_yaw_output_spd, cmd->control_dt);

    /* 一次性提交三轴模式、参考和前馈。只由电机任务清 PID 历史。 */
    taskENTER_CRITICAL();
    if (cmd->clear_pid) {
        RequestPIDClear();
    } else {
        /* 按实测位置和积分方向逐轴处理。小轴在软限位就卸掉外推积分，
         * 留出至机械挡块的 5°。Pitch 保留支撑，直到抵达机械端点。 */
        const float small_deg = gimbal_feedback_data.small_yaw_totalangle - SMALL_ZERO_DEG;
        const float small_i = small_yaw_motor->motor_controller.speed_PID.Iout;
        if (fabsf(small_deg) >= YP_DEG(YP_SMALL_RANGE) && small_i * small_deg > 0.0f)
            DJIMotorRequestPIDClear(small_yaw_motor);
        const float pitch_i = pitch_motor->motor_controller.speed_PID.Iout;
        if ((pitch_deg <= PITCH_MOTOR_MIN + PITCH_STOP_BAND_DEG && pitch_i < 0.0f) ||
            (pitch_deg >= PITCH_MOTOR_MAX - PITCH_STOP_BAND_DEG && pitch_i > 0.0f))
            DJIMotorRequestPIDClear(pitch_motor);
    }
    SelectBigYawLoop(homing);
    big_ff_rad_s = homing ? 0.0f : cmd->big_ff_rad_s;
    big_yaw_damping_raw = damping;
    small_ff_deg_s = cmd->small_ff_deg_s;
    pitch_ff_deg_s = cmd->pitch_ff_deg_s;
    pitch_hold_raw = gravity;
    pitch_friction_raw = friction;
    pitch_recovery_raw = recovery;
    pitch_drive_ff_raw = gravity + friction + recovery;
    LKMotorSetRefLimited(big_yaw_motor, homing ? cmd->big_ff_rad_s : cmd->big_yaw, BIG_YAW_CURRENT_LIMIT_RAW);
    DJIMotorSetRef(small_yaw_motor, SmallMotorDeg(cmd->small_yaw - SMALL_ZERO_DEG));
    DJIMotorSetRef(pitch_motor, pitch_ref);
    LKMotorEnable(big_yaw_motor);
    DJIMotorEnable(small_yaw_motor);
    DJIMotorEnable(pitch_motor);
    taskEXIT_CRITICAL();
    return 1;
}
