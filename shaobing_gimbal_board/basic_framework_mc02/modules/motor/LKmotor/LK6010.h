#ifndef LK6010_H
#define LK6010_H

#include "stdint.h"
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "motor_guard.h"
#include "daemon.h"
#include "math.h"

#define LK_MOTOR_MX_CNT 4 // 最多允许4个LK电机使用多电机指令,挂载在一条总线上

/* LK CAN V2.3 0x280 iqControl: signed +/-2000 = +/-32 A.
 * A1 replies use a different scale for measured iq. */
#define I_MAX 2000
#define I_MIN (-I_MAX)
#define LK_IQ_CMD_MAX_MA 32000
#define LK_IQ_CMD_MA_PER_RAW (LK_IQ_CMD_MAX_MA / I_MAX)
#define LK_IQ_CMD_FROM_MA(ma) ((ma) / LK_IQ_CMD_MA_PER_RAW)
#define LK_CURRENT_SMOOTH_COEF 0.95f
#define LK_SPEED_SMOOTH_COEF 0.9f
#define LK_FEEDBACK_TIMEOUT_MS 50u
#define ECD_ANGLE_COEF_LK (360.0f / 65536.0f)
#define ECD_PI_COEF_LK (2.0f*PI/65536.0f)

typedef struct // 6010
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 当前编码器值
    float angle_single_round; // 单圈角度
    float speed_rads;         // 电机端滤波速度，rad/s，保留原协议方向和比例
    int16_t speed_raw_dps;    // 回复 DATA[4:5]，有符号原始速度，1 dps/LSB
    int16_t real_current;     // 滤波后的反馈 iq 原始码，0xA1 的 ±2048 对应 ±33 A
    uint8_t temperature;      // 温度,C°

    float total_angle;   // 总角度
    int32_t total_round; // 总圈数

    float feed_dt;
    uint32_t feed_dwt_cnt;
} LKMotor_Measure_t;

typedef struct
{
    LKMotor_Measure_t measure;

    Motor_Control_Setting_s motor_settings;

    float *other_angle_feedback_ptr; // 其他反馈来源的反馈数据指针
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;   // 速度前馈，rad/s
    float *current_feedforward_ptr; // 电流前馈指针
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float pid_ref;
    float output_limit; /* CAN raw units, set together with the reference */

    volatile Motor_Working_Type_e stop_flag;
    MotorGuard guard;

    CANInstance *motor_can_ins;

    DaemonInstance *daemon;

} LKMotorInstance;

typedef struct {
    float F_c;      /* 库仑摩擦 */
    float F_s;      /* 总静摩擦（F_s ≥ F_c） */
    float F_v;      /* 粘性摩擦系数 */
    float v_s;      /* Stribeck 特征速度 */
    float v_eps;    /* sign 平滑宽度 */
    float ff_max;
    float enable;
} FrictionFF_t;
/**
 * @brief 初始化LK电机
 *
 * @param config 电机配置
 * @return LKMotorInstance* 返回实例指针
 */
LKMotorInstance *LKMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 设置参考值
 * @attention 注意此函数设定的ref是最外层闭环的输入,若要设定内层闭环的值请通过前馈数据指针设置
 *
 * @param motor 要设置的电机
 * @param ref 设定值
 */
void LKMotorSetRef(LKMotorInstance *motor, float ref);
void LKMotorSetRefLimited(LKMotorInstance *motor, float ref, float limit);

/**
 * @brief 为所有LK电机计算pid/反转/模式控制,并通过bspcan发送电流值(发送CAN报文)
 *
 */
void LKMotorControl();

/**
 * @brief 停止LK电机,之后电机不会响应任何指令
 *
 * @param motor
 */
void LKMotorStop(LKMotorInstance *motor);

/**
 * @brief 启动LK电机
 *
 * @param motor
 */
void LKMotorEnable(LKMotorInstance *motor);

/* 必须已有有效的 8 字节反馈，且最后一帧距今不足 50 ms。 */
uint8_t LKMotorIsOnline(LKMotorInstance *motor);

/* 在屏蔽 CAN 中断的反馈采样区调用，返回并清除运行期间的断流锁存。 */
uint8_t LKMotorConsumeFeedbackLoss(LKMotorInstance *motor);

/* 显式硬清，下一电机拍发零并重置 PID 和 DWT。连续跟踪切换时保留历史。 */
void LKMotorRequestPIDClear(LKMotorInstance *motor);

/********************/

void Get_LK_total_angle(float *totalangle);

void LKMotorOuterLoop(LKMotorInstance *motor, Closeloop_Type_e outer_loop);

#endif // LK6010_H
