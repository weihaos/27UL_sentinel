#include "dji_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算


#ifdef FDCAN
static CANInstance sender_assignment[9] = {
    [0] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [1] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [2] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [3] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [4] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [5] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [6] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [7] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [8] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
};

#else

/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 */
static CANInstance sender_assignment[6] = {
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

#endif

/**
 * @brief 仅为成功注册了电机的分组发送命令。
 */
static uint8_t sender_enable_flag[9] = {0};

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送ID和接收ID,
 *        并对电机进行分组以便处理多电机控制命令
 */
static uint8_t MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    const uint8_t index = (uint8_t)(config->tx_id - 1u);
    const uint8_t gm = motor->motor_type == GM6020;
    uint8_t bus_offset;
    if (config->can_handle == &hcan1)
        bus_offset = 0;
    else if (config->can_handle == &hcan2)
        bus_offset = 3;
#ifdef FDCAN
    else if (config->can_handle == &hcan3)
        bus_offset = 6;
#endif
    else
        return 0;

    config->rx_id = (gm ? 0x205u : 0x201u) + index;
    for (size_t i = 0; i < idx; ++i)
    {
        const CANInstance *other = dji_motor_instance[i]->motor_can_instance;
        if (other->can_handle == config->can_handle && other->rx_id == config->rx_id)
        {
            LOGERROR("[dji_motor] duplicate RX ID 0x%x", (unsigned)config->rx_id);
            return 0;
        }
    }
    /* 每条总线的发送分组依次是 0x1ff、0x200、0x2ff。 */
    motor->message_num = index % 4u;
    motor->sender_group = bus_offset + (gm ? (index < 4 ? 0u : 2u) : (index < 4 ? 1u : 0u));
    return 1;
}

/**
 * @todo  是否可以简化多圈角度的计算？
 * @brief 根据返回的can_instance对反馈报文进行解析
 *
 * @param _instance 收到数据的instance,通过遍历与所有电机进行对比以选择正确的实例
 */
static void DecodeDJIMotor(CANInstance *_instance)
{
    if (!_instance || !_instance->id || _instance->rx_len != 8u || _instance->rx_buff[0] >= 0x20u)
        return; // 无效帧不更新在线时间，编码器仅 13 位。
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - DJI_SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * DJI_SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - DJI_CURRENT_SMOOTH_COEF) * measure->real_current +
                            DJI_CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360.0f + measure->angle_single_round;
    MotorFeedbackReceived(&motor->guard, DJI_FEEDBACK_TIMEOUT_MS, motor->stop_flag == MOTOR_ENALBED);
    if (motor->daemon)
        DaemonReload(motor->daemon);
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    if (!motor || DJIMotorIsOnline(motor))
        return;
    LOGWARNING("[dji_motor] motor lost, bus %u, id %u", (unsigned)(motor->sender_group / 3u + 1u),
               (unsigned)motor->motor_can_instance->tx_id);
}

// 电机初始化,返回一个电机实例
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    if (!config || !config->can_init_config.can_handle || idx >= DJI_MOTOR_CNT ||
        config->can_init_config.tx_id < 1u || config->can_init_config.tx_id > 8u ||
        (config->motor_type != M3508 && config->motor_type != M2006 && config->motor_type != GM6020))
        return NULL;
    DJIMotorInstance *instance = calloc(1, sizeof(*instance));
    if (!instance)
        return NULL;

    // motor basic setting 电机基本设置
    instance->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    instance->motor_settings = config->controller_setting_init_config; // 正反转,闭环类型等

    // motor controller init 电机控制器初始化
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    CAN_Init_Config_s can_config = config->can_init_config;
    if (!MotorSenderGrouping(instance, &can_config))
    {
        free(instance);
        return NULL;
    }

    // 注册电机到CAN总线
    can_config.can_module_callback = DecodeDJIMotor;
    can_config.id = instance;
    instance->motor_can_instance = CANRegister(&can_config);
    if (!instance->motor_can_instance)
    {
        free(instance);
        return NULL;
    }

    // 注册守护线程
    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 2, // 20ms未收到数据则丢失
    };
    instance->daemon = DaemonRegister(&daemon_config);

    DJIMotorStop(instance);
    sender_enable_flag[instance->sender_group] = 1;
    dji_motor_instance[idx++] = instance;
    return instance;
}

/* 电流只能通过电机自带传感器监测,后续考虑加入力矩传感器应变片等 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (!motor)
        return;
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
    else
    {
        LOGERROR("[dji_motor] invalid feedback loop");
    }
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    if (!motor)
        return;
    if (motor->stop_flag != MOTOR_STOP)
        motor->guard.reset_pending = 1;
    motor->stop_flag = MOTOR_STOP;
    motor->guard.ref_valid = 0;
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    if (motor)
        motor->stop_flag = MOTOR_ENALBED;
}

uint8_t DJIMotorIsOnline(DJIMotorInstance *motor)
{
    return motor && MotorFeedbackFresh(&motor->guard, DJI_FEEDBACK_TIMEOUT_MS);
}

uint8_t DJIMotorConsumeFeedbackLoss(DJIMotorInstance *motor)
{
    return motor && MotorConsumeFeedbackLoss(&motor->guard);
}

void DJIMotorRequestPIDClear(DJIMotorInstance *motor)
{
    if (motor)
        motor->guard.reset_pending = 1;
}

/* 修改电机的实际闭环对象 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    if (motor)
        motor->motor_settings.outer_loop_type = outer_loop;
}

// 设置参考值
void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{
    if (!motor)
        return;
    motor->motor_controller.pid_ref = ref;
    MotorReferenceReceived(&motor->guard, ref);
}

/* GM6020 用 deg 和 deg/s。3508、2006 保留原有串级配置，同样需要周期更新参考。 */
void DJIMotorControl(void)
{
    for (size_t i = 0; i < idx; ++i)
    {
        DJIMotorInstance *motor = dji_motor_instance[i];
        const Motor_Control_Setting_s *setting = &motor->motor_settings;
        Motor_Controller_s *controller = &motor->motor_controller;
        const MotorLoop loop = {
            .angle = &controller->angle_PID,
            .speed = &controller->speed_PID,
            .current = &controller->current_PID,
            .angle_feedback = setting->angle_feedback_source == OTHER_FEED ?
                              controller->other_angle_feedback_ptr : &motor->measure.total_angle,
            .speed_feedback = setting->speed_feedback_source == OTHER_FEED ?
                              controller->other_speed_feedback_ptr : &motor->measure.speed_aps,
            .speed_ff = controller->speed_feedforward_ptr,
            .current_ff = controller->current_feedforward_ptr,
            .measured_current = motor->measure.real_current,
            .gimbal_limit = motor->motor_type == GM6020 ? GM6020_VOLTAGE_CMD_MAX : 0.0f,
        };
        float ref = controller->pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            ref = -ref;
        int16_t set = MotorLoopStep(&motor->guard, setting, &loop, ref,
                                    motor->stop_flag == MOTOR_ENALBED && DJIMotorIsOnline(motor));
        if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            set = -set;
        if (motor->stop_flag == MOTOR_STOP || motor->guard.reset_pending || motor->guard.feedback_loss_pending)
            set = 0;
        uint8_t *slot = &sender_assignment[motor->sender_group].tx_buff[2u * motor->message_num];
        slot[0] = (uint8_t)((uint16_t)set >> 8);
        slot[1] = (uint8_t)set;
    }
    for (size_t i = 0; i < sizeof(sender_assignment) / sizeof(sender_assignment[0]); ++i)
    {
        if (sender_enable_flag[i])
            CANTransmit(&sender_assignment[i], 1);
    }
}
