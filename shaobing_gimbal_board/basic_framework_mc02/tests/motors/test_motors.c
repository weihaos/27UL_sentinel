#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "LK6010.h"
#include "dji_motor.h"

_Static_assert(GM6020_VOLTAGE_CMD_MAX == 25000 && I_MAX == 2000, "Independent CAN command ranges");
_Static_assert(LK_IQ_CMD_FROM_MA(-32000) == -2000 && LK_IQ_CMD_FROM_MA(32000) == 2000 &&
               LK_IQ_CMD_FROM_MA(0) == 0 && LK_IQ_CMD_FROM_MA(16) == 1 &&
               LK_IQ_CMD_FROM_MA(-16) == -1, "0x280 signed iqControl mapping");

/* Exercise the production CAN callbacks, PID implementation and serializers. */
FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
static uint32_t now_ms;
static int16_t lk_output, gm_output, auxiliary_output, loader_output;
static float gyro, heading, lk_ff, gm_ff, current_ff;
static LKMotorInstance *lk;
static DJIMotorInstance *gm, *auxiliary, *loader;
static CANInstance *interrupt_on_tick;

uint32_t HAL_GetTick(void)
{
    if (interrupt_on_tick)
    {
        CANInstance *can = interrupt_on_tick;
        interrupt_on_tick = NULL;
        can->can_module_callback(can);
    }
    return now_ms;
}

float DWT_GetDeltaT(uint32_t *last)
{
    const uint32_t elapsed = now_ms - *last;
    *last = now_ms;
    return elapsed * 0.001f;
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    static CANInstance instances[4];
    static size_t count;
    assert(count < 4);
    CANInstance *can = &instances[count++];
    can->id = config->id;
    can->can_module_callback = config->can_module_callback;
    can->rx_id = config->rx_id;
    can->can_handle = config->can_handle;
    can->txconf.Identifier = config->tx_id;
    return can;
}

uint8_t CANTransmit(CANInstance *can, float timeout)
{
    (void)timeout;
    const uint8_t *bytes = can->tx_buff;
    if (can->can_handle == &hfdcan3)
    {
        assert(can->txconf.Identifier == 0x280);
        assert(!(bytes[0] | bytes[1] | bytes[4] | bytes[5] | bytes[6] | bytes[7]));
        lk_output = (int16_t)(bytes[2] | (bytes[3] << 8));
    }
    else if (can->can_handle == &hfdcan1)
    {
        assert(can->txconf.Identifier == 0x1ff);
        gm_output = (int16_t)((bytes[0] << 8) | bytes[1]);
    }
    else
    {
        assert(can->can_handle == &hfdcan2 && can->txconf.Identifier == 0x200);
        auxiliary_output = (int16_t)((bytes[0] << 8) | bytes[1]);
        loader_output = (int16_t)((bytes[4] << 8) | bytes[5]);
    }
    return 1;
}

DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    static DaemonInstance daemons[4];
    static size_t count;
    assert(count < 4);
    daemons[count].reload_count = config->reload_count;
    return &daemons[count++];
}

void DaemonReload(DaemonInstance *daemon) { daemon->temp_count = daemon->reload_count; }

static void feedback(CANInstance *can, uint8_t length)
{
    can->rx_len = length;
    can->can_module_callback(can);
}

static void step(void)
{
    LKMotorControl();
    DJIMotorControl();
    ++now_ms;
}

static void fresh(void)
{
    feedback(lk->motor_can_ins, 8);
    feedback(gm->motor_can_instance, 8);
}

static void command(void)
{
    LKMotorSetRef(lk, 1.0f);
    DJIMotorSetRef(gm, 4.0f);
    LKMotorEnable(lk);
    DJIMotorEnable(gm);
}

static void init(void)
{
    Motor_Init_Config_s config = {
        .motor_type = LK6010,
        .can_init_config = {.can_handle = &hcan3, .tx_id = 2},
        .controller_setting_init_config = {
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = OTHER_FEED,
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .controller_param_init_config = {
            .angle_PID = {.Kp = 1, .MaxOut = 2},
            .speed_PID = {.Kp = 100, .Ki = 1, .MaxOut = 4000, .IntegralLimit = 100, .Improve = PID_Integral_Limit},
            .speed_feedforward_ptr = &lk_ff, .current_feedforward_ptr = &current_ff,
            .other_speed_feedback_ptr = &gyro, .other_angle_feedback_ptr = &heading,
        },
    };
    assert(!LKMotorInit(NULL) && !DJIMotorInit(NULL));
    assert(!LKMotorIsOnline(NULL) && !DJIMotorIsOnline(NULL));
    assert(!LKMotorConsumeFeedbackLoss(NULL) && !DJIMotorConsumeFeedbackLoss(NULL));
    lk = LKMotorInit(&config);
    assert(!LKMotorInit(&config));
    config.motor_type = GM6020;
    config.can_init_config.can_handle = &hcan1;
    config.can_init_config.tx_id = 9;
    assert(!DJIMotorInit(&config));
    config.can_init_config.tx_id = 1;
    config.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    config.controller_param_init_config.angle_PID.MaxOut = 120;
    config.controller_param_init_config.speed_feedforward_ptr = &gm_ff;
    config.controller_param_init_config.speed_PID.MaxOut = GM6020_VOLTAGE_CMD_MAX;
    gm = DJIMotorInit(&config);
    config.motor_type = M3508;
    config.can_init_config.can_handle = &hcan2;
    config.controller_setting_init_config.outer_loop_type = SPEED_LOOP;
    config.controller_setting_init_config.close_loop_type = SPEED_LOOP;
    config.controller_setting_init_config.feedforward_flag = FEEDFORWARD_NONE;
    auxiliary = DJIMotorInit(&config);
    config.motor_type = M2006;
    config.can_init_config.tx_id = 3;
    config.controller_setting_init_config.close_loop_type = ALL_THREE_LOOP;
    config.controller_param_init_config.current_PID = (PID_Init_Config_s){.Kp = 1, .MaxOut = 10000};
    loader = DJIMotorInit(&config);
    assert(lk && gm && auxiliary && loader);
    assert(lk->motor_can_ins->rx_id == 0x142 && gm->motor_can_instance->rx_id == 0x205);
}

static void test_startup(void)
{
    assert(lk->stop_flag == MOTOR_STOP && gm->stop_flag == MOTOR_STOP);
    feedback(lk->motor_can_ins, 7);
    feedback(gm->motor_can_instance, 7);
    gm->motor_can_instance->rx_buff[0] = 0x20;
    feedback(gm->motor_can_instance, 8);
    gm->motor_can_instance->rx_buff[0] = 0;
    command();
    step();
    assert(!LKMotorIsOnline(lk) && !DJIMotorIsOnline(gm));
    assert(!lk_output && !gm_output);
    fresh();
    step();
    assert(LKMotorIsOnline(lk) && DJIMotorIsOnline(gm));
    assert(!LKMotorConsumeFeedbackLoss(lk) && !DJIMotorConsumeFeedbackLoss(gm));
    assert(!lk_output && !gm_output);
    command();
    step();
    assert(!lk_output && !gm_output);
}

static void test_feedback_and_feedforward(void)
{
    gyro = 0.25f;
    lk_ff = 0.5f;
    gm_ff = -1.0f;
    step();
    assert(lk_output == 125 && gm_output == 300);
    assert(lk->speed_PID.Measure == 0.25f);
    assert(lk_ff == 0.5f && gm_ff == -1.0f);
    lk->motor_settings.angle_feedback_source = OTHER_FEED;
    heading = -8;
    lk_ff = -1;
    DJIMotorSetRef(gm, 150);
    gm_ff = -10;
    step();
    assert(lk->speed_PID.Ref == 2 && gm->motor_controller.speed_PID.Ref == 120);
    lk_ff = 1;
    gm_ff = 10;
    step();
    assert(lk->speed_PID.Ref == 2 && gm->motor_controller.speed_PID.Ref == 120);
    current_ff = 30000;
    const float old_i = gm->motor_controller.speed_PID.Iout;
    step();
    assert(lk_output == 2000 && gm_output == 25000);
    assert(gm->motor_controller.speed_PID.Iout == old_i);
    heading = 10;
    DJIMotorSetRef(gm, -150);
    step();
    assert(gm->motor_controller.speed_PID.Iout < old_i);
    current_ff = -30000;
    step();
    assert(lk_output == -2000 && gm_output == -25000);
    current_ff = lk_ff = gm_ff = gyro = heading = 0.0f;
}

static void drive(float big_ref, float gm_ref)
{
    fresh();
    LKMotorSetRef(lk, big_ref);
    DJIMotorSetRef(gm, gm_ref);
    LKMotorEnable(lk);
    DJIMotorEnable(gm);
    step();
}

static void test_protocol_limits(void)
{
    PIDInstance *speed = &gm->motor_controller.speed_PID;
    speed->MaxOut = 32000; // Both PIs deliberately exceed their protocol limits.
    for (int sign = -1; sign <= 1; sign += 2)
    {
        LKMotorStop(lk);
        DJIMotorStop(gm);
        current_ff = sign * 22500;
        drive(0, 0); // Stop and enable between motor ticks must still clear history.
        assert(!lk_output && !gm_output);
        drive(0, 0);
        assert(lk_output == sign * 2000 && gm_output == sign * 22500);
        current_ff = sign * 30000;
        drive(sign, sign);
        assert(lk_output == sign * 2000 && gm_output == sign * 25000);
        assert(lk->speed_PID.Iout == 0 && speed->Iout == 0);
        drive(-sign, -sign); // Still clipped, but reverse integration must be possible.
        assert(lk_output == sign * 2000 && gm_output == sign * 25000);
        assert(sign * lk->speed_PID.Iout < 0 && sign * speed->Iout < 0);
    }
    speed->MaxOut = 17000;
    lk->speed_PID.MaxOut = 1000;
    drive(0, 0);
    assert(lk_output == 1000 && gm_output == 17000);
    speed->MaxOut = GM6020_VOLTAGE_CMD_MAX;
    lk->speed_PID.MaxOut = 4000;
    current_ff = 0;
}

static void test_steady_pi_hold(void)
{
    const PID_Improvement_e flags = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement;
    LKMotorStop(lk);
    DJIMotorStop(gm);
    step();
    PIDInstance *speed = &gm->motor_controller.speed_PID;
    lk->motor_settings.feedforward_flag = SPEED_FEEDFORWARD;
    lk->angle_PID.Kp = 0.04363323f;
    lk->angle_PID.MaxOut = 0.9075712f;
    lk->angle_PID.Improve = flags;
    lk->speed_PID = (PIDInstance){.Kp = 213.41f, .Ki = 685.98f, .MaxOut = I_MAX,
                                  .IntegralLimit = I_MAX, .Improve = flags};
    gm->motor_settings.feedforward_flag = CURRENT_FEEDFORWARD;
    gm->motor_controller.angle_PID.Kp = 6;
    gm->motor_controller.angle_PID.MaxOut = 35;
    gm->motor_controller.angle_PID.Improve = flags;
    *speed = (PIDInstance){.Kp = 26.498f, .Ki = 88.326f, .MaxOut = GM6020_VOLTAGE_CMD_MAX,
                           .IntegralLimit = 2500, .Improve = flags};
    current_ff = 4171;
    drive(5, 2);
    assert(!lk_output && !gm_output);
    for (unsigned i = 0; i < 100; ++i)
        drive(5, 2);
    const float lk_i = lk->speed_PID.Iout, pitch_i = speed->Iout;
    assert(lk_i > 14 && lk_i < 16 && pitch_i > 104 && pitch_i < 107);
    for (unsigned i = 0; i < 200; ++i)
    {
        drive(0, 0); // Continuous enable and exact speed match must retain support.
        assert(lk->speed_PID.Iout == lk_i && speed->Iout == pitch_i);
        assert(lk_output == (int16_t)lk_i && gm_output == (int16_t)(4171 + pitch_i));
    }
    for (unsigned i = 0; i < 1000; ++i)
        drive(0, 30); // Saturate the pitch integral only, with support still active.
    assert(speed->Ref == 35 && speed->Iout == 2500 && gm_output == 7598);
    LKMotorStop(lk);
    DJIMotorStop(gm);
    step();
    assert(!lk_output && !gm_output && !lk->speed_PID.Iout && !speed->Iout);
    drive(0, 0);
    assert(!lk_output && !gm_output);
    drive(0, 0);
    assert(!lk_output && gm_output == 4171);

    DJIMotorStop(gm);
    gm->motor_settings.feedforward_flag = SPEED_FEEDFORWARD;
    gm->motor_controller.angle_PID.MaxOut = 120;
    *speed = (PIDInstance){.Kp = 66.245f, .Ki = 397.469f, .MaxOut = GM6020_VOLTAGE_CMD_MAX,
                           .IntegralLimit = 2500, .Improve = flags};
    gm_ff = -20;
    drive(0, 30);
    assert(!gm_output);
    drive(0, 30);
    assert(speed->Ref == 120 && gm_output == 7973);
    gm_ff = current_ff = 0;
}

static void test_stop_and_resume(void)
{
    command();
    gm->motor_controller.speed_PID.Iout = 12.0f;
    DJIMotorSetRef(gm, 0.0f);
    step();
    assert(gm_output == 12);
    LKMotorStop(lk);
    DJIMotorStop(gm);
    step();
    assert(!lk_output && !gm_output);
    assert(lk->speed_PID.Iout == 0 && gm->motor_controller.speed_PID.Iout == 0);
    now_ms += 3000;
    fresh();
    assert(!LKMotorConsumeFeedbackLoss(lk) && !DJIMotorConsumeFeedbackLoss(gm));
    LKMotorEnable(lk);
    DJIMotorEnable(gm);
    step();
    step();
    assert(!lk_output && !gm_output);
    command();
    step();
    assert(!lk_output && !gm_output);
    step();
    assert(lk_output == 100 && gm_output == 400);
    assert(lk->speed_PID.dt < 0.002f && gm->motor_controller.speed_PID.dt < 0.002f);
}

static void test_pid_clear(void)
{
    LKMotorRequestPIDClear(lk);
    DJIMotorRequestPIDClear(gm);
    assert(lk->speed_PID.Iout != 0 && gm->motor_controller.speed_PID.Iout != 0);
    step();
    assert(!lk_output && !gm_output);
    assert(lk->speed_PID.Iout == 0 && gm->motor_controller.speed_PID.Iout == 0);
    assert(lk->speed_PID.Last_Err == 0 && gm->motor_controller.speed_PID.Last_Err == 0);
    assert(lk->speed_PID.Kp == 100 && gm->motor_controller.angle_PID.MaxOut == 120);
    step();
    assert(lk_output == 100 && gm_output == 400);
}

static void test_timeouts_and_wrap(void)
{
    LKMotorStop(lk);
    DJIMotorStop(gm);
    now_ms = UINT32_MAX - 3u;
    fresh();
    command();
    step();
    for (unsigned i = 1; i < 10; ++i)
    {
        step();
        assert(lk_output && gm_output);
    }
    step();
    assert(!lk_output && !gm_output);
    assert(LKMotorIsOnline(lk) && DJIMotorIsOnline(gm));
    for (unsigned age = 11; age <= 50; ++age)
    {
        command();
        if (age == 19)
            feedback(gm->motor_can_instance, 7);
        assert(DJIMotorIsOnline(gm) == (age < 20));
        assert(LKMotorIsOnline(lk) == (age < 50));
        step();
        if (age >= 20)
            assert(!gm_output);
    }
    assert(!lk_output);
    fresh();
    step();
    step();
    assert(!lk_output && !gm_output);
    assert(LKMotorConsumeFeedbackLoss(lk) && DJIMotorConsumeFeedbackLoss(gm));
    assert(!LKMotorConsumeFeedbackLoss(lk) && !DJIMotorConsumeFeedbackLoss(gm));
    command();
    step();
    assert(!gm_output && !lk_output);
    step();
    assert(gm_output && lk_output);
}

static void test_gap_between_samples(uint8_t test_lk)
{
    LKMotorStop(lk);
    DJIMotorStop(gm);
    now_ms = UINT32_MAX - 5u;
    fresh();
    const uint32_t gap = test_lk ? LK_FEEDBACK_TIMEOUT_MS : DJI_FEEDBACK_TIMEOUT_MS;
    for (uint32_t age = 0; age < gap; ++age)
    {
        feedback(test_lk ? gm->motor_can_instance : lk->motor_can_ins, 8);
        command();
        step();
    }
    assert(lk_output && gm_output); // Last poll at timeout minus one millisecond.
    fresh(); // Receive at exactly 20/50 ms before the next application poll.
    assert(LKMotorIsOnline(lk) && DJIMotorIsOnline(gm));
    LKMotorRequestPIDClear(lk);
    DJIMotorRequestPIDClear(gm);
    step();
    fresh();
    command();
    step();
    assert(test_lk ? (!lk_output && gm_output) : (lk_output && !gm_output));
    assert(LKMotorConsumeFeedbackLoss(lk) == test_lk);
    assert(DJIMotorConsumeFeedbackLoss(gm) == !test_lk);
    assert(!LKMotorConsumeFeedbackLoss(lk) && !DJIMotorConsumeFeedbackLoss(gm));
    LKMotorStop(lk);
    DJIMotorStop(gm);
    step();
    now_ms += 100u;
    fresh(); // A stopped motor's first frame must not relatch a gap.
    assert(!LKMotorConsumeFeedbackLoss(lk) && !DJIMotorConsumeFeedbackLoss(gm));
    command();
    step();
    assert(!lk_output && !gm_output);
    step();
    assert(lk_output && gm_output);
}

static void test_invalid_values(void)
{
    lk->other_speed_feedback_ptr = NULL;
    gm_ff = NAN;
    step();
    assert(!lk_output && !gm_output);
    lk->other_speed_feedback_ptr = &gyro;
    gm_ff = 0;
    step();
    step();
    assert(gm_output && lk_output);
    LKMotorSetRef(lk, NAN);
    DJIMotorSetRef(gm, INFINITY);
    step();
    assert(!lk_output && !gm_output);
}

static void test_auxiliary_motor(DJIMotorInstance *motor, const int16_t *output)
{
    feedback(motor->motor_can_instance, 8);
    DJIMotorSetRef(motor, 1.0f);
    DJIMotorEnable(motor);
    for (unsigned i = 0; i < 10; ++i)
        step();
    assert(*output == 100);
    step(); // An old command expires while feedback is still valid.
    assert(DJIMotorIsOnline(motor) && !*output);
    DJIMotorSetRef(motor, 1.0f);
    step();
    step();
    assert(*output == 100);
    DJIMotorStop(motor);
    step();
    DJIMotorEnable(motor);
    step();
    step();
    assert(!*output);
    DJIMotorSetRef(motor, 1.0f);
    step();
    step();
    assert(*output == 100);
    now_ms += 2;
    feedback(motor->motor_can_instance, 8); // Exactly 20 ms since the previous frame.
    step();
    step();
    assert(!*output && DJIMotorConsumeFeedbackLoss(motor));
    step();
    step();
    assert(!*output);
    DJIMotorSetRef(motor, 1.0f);
    step();
    step();
    assert(*output == 100);
    DJIMotorStop(motor);
    step();
    assert(!*output);
}

static void test_concurrent_refresh(void)
{
    fresh();
    now_ms += 51;
    interrupt_on_tick = lk->motor_can_ins;
    assert(LKMotorIsOnline(lk));
    interrupt_on_tick = gm->motor_can_instance;
    assert(DJIMotorIsOnline(gm));
}

int main(void)
{
    init();
    test_startup();
    test_feedback_and_feedforward();
    test_protocol_limits();
    test_stop_and_resume();
    test_pid_clear();
    test_timeouts_and_wrap();
    test_gap_between_samples(0);
    test_gap_between_samples(1);
    test_invalid_values();
    test_auxiliary_motor(auxiliary, &auxiliary_output);
    test_auxiliary_motor(loader, &loader_output);
    test_steady_pi_hold();
    test_concurrent_refresh();
    puts("PASS motors: startup, feedforward, GM/LK limits, PI hold, stop/resume, PID clear, timeout latch, wrap, invalid inputs, auxiliary");
    return 0;
}
