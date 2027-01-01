#include "LK6010.h"
#include "stdlib.h"
#include "general_def.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static uint8_t idx;
static LKMotorInstance *lkmotor_instance[LK_MOTOR_MX_CNT] = {NULL};
static CANInstance *sender_instance; // 多电机发送时使用的caninstance(当前保存的是注册的第一个电机的caninstance)
// 后续考虑兼容单电机和多电机指令.


/**
 * @brief 电机反馈报文解析
 *
 * @param _instance 发生中断的caninstance
 */
static void LKMotorDecode(CANInstance *_instance)
{
    if (!_instance || !_instance->id || _instance->rx_len != 8u)
        return;
    LKMotorInstance *motor = (LKMotorInstance *)_instance->id; // 通过caninstance保存的father id获取对应的motorinstance
    LKMotor_Measure_t *measure = &motor->measure;
    uint8_t *rx_buff = _instance->rx_buff;

    measure->feed_dt = DWT_GetDeltaT(&measure->feed_dwt_cnt);

    measure->last_ecd = measure->ecd;
    measure->ecd = (uint16_t)((rx_buff[7] << 8) | rx_buff[6]);

    measure->angle_single_round = ECD_ANGLE_COEF_LK * measure->ecd;

    measure->speed_raw_dps = (int16_t)(((uint16_t)rx_buff[5] << 8) | rx_buff[4]);
    measure->speed_rads = (1 - LK_SPEED_SMOOTH_COEF) * measure->speed_rads +
                          DEGREE_2_RAD * LK_SPEED_SMOOTH_COEF * (float)measure->speed_raw_dps;

    measure->real_current = (1 - LK_CURRENT_SMOOTH_COEF) * measure->real_current +
                            LK_CURRENT_SMOOTH_COEF * (float)((int16_t)(rx_buff[3] << 8 | rx_buff[2]));

    measure->temperature = rx_buff[1];

    if (measure->ecd - measure->last_ecd > 32768)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -32768)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360.0f + measure->angle_single_round;
    MotorFeedbackReceived(&motor->guard, LK_FEEDBACK_TIMEOUT_MS, motor->stop_flag == MOTOR_ENALBED);
    if (motor->daemon)
        DaemonReload(motor->daemon);
}

static void LKMotorLostCallback(void *motor_ptr)
{
    LKMotorInstance *motor = (LKMotorInstance *)motor_ptr;
    if (!motor || LKMotorIsOnline(motor))
        return;
    LOGWARNING("[LKMotor] motor lost, RX ID 0x%x", (unsigned)motor->motor_can_ins->rx_id);
}

LKMotorInstance *LKMotorInit(Motor_Init_Config_s *config)
{
    if (!config || !config->can_init_config.can_handle || idx >= LK_MOTOR_MX_CNT ||
        config->can_init_config.tx_id < 1u || config->can_init_config.tx_id > 4u ||
        (sender_instance && sender_instance->can_handle != config->can_init_config.can_handle))
        return NULL;
    CAN_Init_Config_s can_config = config->can_init_config;
    can_config.rx_id = 0x140u + can_config.tx_id;
    can_config.tx_id = 0x280u;
    for (size_t i = 0; i < idx; ++i)
        if (lkmotor_instance[i]->motor_can_ins->rx_id == can_config.rx_id)
            return NULL;
    LKMotorInstance *motor = calloc(1, sizeof(*motor));
    if (!motor)
        return NULL;

    motor->motor_settings = config->controller_setting_init_config;
    motor->output_limit = I_MAX;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    motor->current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;

    can_config.id = motor;
    can_config.can_module_callback = LKMotorDecode;
    motor->motor_can_ins = CANRegister(&can_config);
    if (!motor->motor_can_ins)
    {
        free(motor);
        return NULL;
    }

    if (idx == 0) // 用第一个电机的can instance发送数据
        sender_instance = motor->motor_can_ins;

    LKMotorStop(motor);
    DWT_GetDeltaT(&motor->measure.feed_dwt_cnt);
    lkmotor_instance[idx++] = motor;

    Daemon_Init_Config_s daemon_config = {
        .callback = LKMotorLostCallback,
        .owner_id = motor,
        .reload_count = 5, // 50ms
    };
    motor->daemon = DaemonRegister(&daemon_config);

    return motor;
}

/* 0x280 一帧四个小端有符号命令。本车 2 号大轴仍写入字节 2、3。 */
void LKMotorControl(void)
{
    if (!sender_instance)
        return;
    memset(sender_instance->tx_buff, 0, sizeof(sender_instance->tx_buff));
    for (size_t i = 0; i < idx; ++i)
    {
        LKMotorInstance *motor = lkmotor_instance[i];
        const Motor_Control_Setting_s *setting = &motor->motor_settings;
        const MotorLoop loop = {
            .angle = &motor->angle_PID,
            .speed = &motor->speed_PID,
            .current = &motor->current_PID,
            .angle_feedback = setting->angle_feedback_source == OTHER_FEED ?
                              motor->other_angle_feedback_ptr : &motor->measure.total_angle,
            .speed_feedback = setting->speed_feedback_source == OTHER_FEED ?
                              motor->other_speed_feedback_ptr : &motor->measure.speed_rads,
            .speed_ff = motor->speed_feedforward_ptr,
            .current_ff = motor->current_feedforward_ptr,
            .measured_current = motor->measure.real_current,
            .gimbal_limit = motor->output_limit,
        };
        int16_t set = MotorLoopStep(&motor->guard, setting, &loop, motor->pid_ref,
                                    motor->stop_flag == MOTOR_ENALBED && LKMotorIsOnline(motor));
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            set = -set;
        if (motor->stop_flag == MOTOR_STOP || motor->guard.reset_pending || motor->guard.feedback_loss_pending)
            set = 0;
        const size_t slot = (motor->motor_can_ins->rx_id - 0x141u) * 2u;
        sender_instance->tx_buff[slot] = (uint8_t)set;
        sender_instance->tx_buff[slot + 1u] = (uint8_t)((uint16_t)set >> 8);
    }
    CANTransmit(sender_instance, 0.2f);
}

void LKMotorStop(LKMotorInstance *motor)
{
    if (!motor)
        return;
    if (motor->stop_flag != MOTOR_STOP)
        motor->guard.reset_pending = 1;
    motor->stop_flag = MOTOR_STOP;
    motor->guard.ref_valid = 0;
}

void LKMotorEnable(LKMotorInstance *motor)
{
    if (motor)
        motor->stop_flag = MOTOR_ENALBED;
}

void LKMotorSetRef(LKMotorInstance *motor, float ref)
{
    LKMotorSetRefLimited(motor, ref, I_MAX);
}

void LKMotorSetRefLimited(LKMotorInstance *motor, float ref, float limit)
{
    if (!motor)
        return;
    if (!isfinite(ref) || !(limit > 0 && limit <= I_MAX)) {
        LKMotorStop(motor);
        return;
    }
    motor->output_limit = limit;
    motor->pid_ref = ref;
    MotorReferenceReceived(&motor->guard, ref);
}

uint8_t LKMotorIsOnline(LKMotorInstance *motor)
{
    return motor && MotorFeedbackFresh(&motor->guard, LK_FEEDBACK_TIMEOUT_MS);
}

uint8_t LKMotorConsumeFeedbackLoss(LKMotorInstance *motor)
{
    return motor && MotorConsumeFeedbackLoss(&motor->guard);
}

void LKMotorRequestPIDClear(LKMotorInstance *motor)
{
    if (motor)
        motor->guard.reset_pending = 1;
}

void Get_LK_total_angle(float *totalangle)
{
    if (totalangle && idx)
        *totalangle = lkmotor_instance[0]->measure.total_angle;
}

void LKMotorOuterLoop(LKMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    if (motor)
        motor->motor_settings.outer_loop_type = outer_loop;
}
