#include "gimbal.h"
#include "gimbal_calibration.h"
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

/* 手动、保持和视觉共用位置 P、速度 PI。LK 速度为 rad/s，GM 为 deg/s。 */
#define LK_SCALE LK_RAW_PER_NM(I_MAX)
#define GM_SCALE GM_SPEED_SCALE(GM6020_VOLTAGE_CMD_MAX)
#define PID_FLAGS (PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement)

void GimbalInit(void)
{
    gimba_IMU_data = INS_Init();
    Motor_Init_Config_s big = {
        .can_init_config = { .can_handle = &hcan3, .tx_id = 2 },
        .controller_param_init_config = {
            .angle_PID = { .Kp = YP_RAD(2.5f), .MaxOut = YP_RAD(52.0f), .Improve = PID_FLAGS },
            .speed_PID = { .Kp = 1.4f * LK_SCALE, .Ki = 4.5f * LK_SCALE,
                           .IntegralLimit = LK_WORK_LIMIT(I_MAX), .MaxOut = LK_WORK_LIMIT(I_MAX), .Improve = PID_FLAGS },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
            .speed_feedforward_ptr = &big_ff_rad_s
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, .feedforward_flag = SPEED_FEEDFORWARD
        },
        .motor_type = LK6010
    };
    Motor_Init_Config_s small = {
        .can_init_config = { .can_handle = &hcan1, .tx_id = 1 },
        .controller_param_init_config = {
            .angle_PID = { .Kp = 6.0f, .MaxOut = 120, .Improve = PID_FLAGS },
            .speed_PID = { .Kp = 1.5f * GM_SCALE, .Ki = 9.0f * GM_SCALE, .IntegralLimit = 2500,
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
            .angle_PID = { .Kp = 6.0f, .MaxOut = 35, .Improve = PID_FLAGS },
            .speed_PID = { .Kp = 0.6f * GM_SCALE, .Ki = 2.0f * GM_SCALE, .IntegralLimit = 2500,
                           .MaxOut = GM6020_VOLTAGE_CMD_MAX, .Improve = PID_FLAGS },
            .speed_feedforward_ptr = &pitch_ff_deg_s,
            .current_feedforward_ptr = &pitch_hold_raw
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
static uint8_t SensorsReady(void)
{
    uint8_t lost = LKMotorConsumeFeedbackLoss(big_yaw_motor);
    lost |= DJIMotorConsumeFeedbackLoss(small_yaw_motor);
    lost |= DJIMotorConsumeFeedbackLoss(pitch_motor);
    lost |= INS_ConsumeYawLoss();
    return !lost && INS_YawValid() && LKMotorIsOnline(big_yaw_motor) &&
           DJIMotorIsOnline(small_yaw_motor) && DJIMotorIsOnline(pitch_motor);
}

/* 同拍先采样再分配。中断屏蔽仅覆盖反馈复制，不包含计算和消息发布。 */
void GimbalSample(void)
{
    Gimbal_Upload_Data_s *f = &gimbal_feedback_data;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    f->feedback_valid = SensorsReady();
    if (f->feedback_valid) {
        f->gimbal_imu_data = *gimba_IMU_data;
        f->yaw_motor_single_round_angle = big_yaw_motor->measure.angle_single_round;
        f->big_yaw_totalangle = big_yaw_motor->measure.total_angle;
        f->small_yaw_totalangle = small_yaw_motor->measure.total_angle;
        f->pitch_totalangle = pitch_motor->measure.total_angle;
        f->big_yaw_ecd = big_yaw_motor->measure.ecd;
        f->big_yaw_spd = f->gimbal_imu_data.Gyro[2];
    }
    __set_PRIMASK(mask);
    f->feedback_valid = f->feedback_valid && isfinite(f->gimbal_imu_data.YawTotalAngle) &&
        isfinite(f->big_yaw_spd) && isfinite(f->yaw_motor_single_round_angle) &&
        fabsf(f->small_yaw_totalangle - SMALL_ZERO_DEG) <= SMALL_STOP_DEG &&
        f->pitch_totalangle >= PITCH_MOTOR_MIN - PITCH_FEEDBACK_MARGIN_DEG &&
        f->pitch_totalangle <= PITCH_MOTOR_MAX + PITCH_FEEDBACK_MARGIN_DEG;
    PubPushMessage(gimbal_pub, f);
}

static void RequestPIDClear(void)
{
    LKMotorRequestPIDClear(big_yaw_motor);
    DJIMotorRequestPIDClear(small_yaw_motor);
    DJIMotorRequestPIDClear(pitch_motor);
}

uint8_t GimbalTask(void)
{
    static float gravity_weight;
    Gimbal_Ctrl_Cmd_s *cmd = &gimbal_cmd_recv;
    uint8_t received = SubGetMessage(gimbal_sub, cmd);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t ready = SensorsReady() && gimbal_feedback_data.feedback_valid;
    __set_PRIMASK(mask);
    if (!received || !ready ||
        (cmd->gimbal_mode != GIMBAL_GYRO_MODE && cmd->gimbal_mode != GIMBAL_AIM_MODE) ||
        !isfinite(cmd->big_yaw) || !isfinite(cmd->small_yaw) || !isfinite(cmd->pitch) ||
        !isfinite(cmd->big_ff_rad_s) || !isfinite(cmd->small_ff_deg_s) || !isfinite(cmd->tracking_weight) ||
        !isfinite(cmd->pitch_ff_deg_s) || !(cmd->control_dt > 0.0f && cmd->control_dt < 0.010f)) {
        taskENTER_CRITICAL();
        LKMotorStop(big_yaw_motor);
        DJIMotorStop(small_yaw_motor);
        DJIMotorStop(pitch_motor);
        gravity_weight = pitch_hold_raw = pitch_ff_deg_s = small_ff_deg_s = big_ff_rad_s = 0.0f;
        taskEXIT_CRITICAL();
        return received && ready && cmd->gimbal_mode == GIMBAL_ZERO_FORCE;
    }

    /* 避免重使能时一拍长周期直接给满支撑。第一拍电机任务仍按停机保护发零。 */
    gravity_weight = fminf(1.0f, gravity_weight + fminf(0.5f, cmd->control_dt / PITCH_SUPPORT_RAMP_S));
    const float gravity = gravity_weight * PitchGravityRaw(gimbal_feedback_data.pitch_totalangle,
                                                           GM6020_VOLTAGE_CMD_MAX);

    /* 一次性提交三轴模式、参考和前馈。只由电机任务清 PID 历史。 */
    taskENTER_CRITICAL();
    if (cmd->clear_pid) RequestPIDClear();
    big_ff_rad_s = cmd->big_ff_rad_s;
    small_ff_deg_s = cmd->small_ff_deg_s;
    pitch_ff_deg_s = cmd->pitch_ff_deg_s;
    pitch_hold_raw = gravity;
    LKMotorSetRef(big_yaw_motor, cmd->big_yaw);
    DJIMotorSetRef(small_yaw_motor, SmallMotorDeg(cmd->small_yaw - SMALL_ZERO_DEG));
    DJIMotorSetRef(pitch_motor, YawPitchClamp(cmd->pitch, PITCH_MOTOR_MIN, PITCH_MOTOR_MAX));
    LKMotorEnable(big_yaw_motor);
    DJIMotorEnable(small_yaw_motor);
    DJIMotorEnable(pitch_motor);
    taskEXIT_CRITICAL();
    return 1;
}
