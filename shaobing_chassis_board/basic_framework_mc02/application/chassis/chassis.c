/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "arm_math.h"
#include "bsp_dwt.h"
#include "controller.h"
#include "dji_motor.h"
#include "general_def.h"
#include "message_center.h"
#include "referee_UI.h"
#include "referee_task.h"
#include "remote_control.h"
#include "robot_def.h"
#include "super_cap.h"
#include"powerlimite.h"
#include "lpf.h"
#include "bsp_usart.h"
#include "chassis_guard.h"
#include <string.h>
/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体
 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
LowPassFilter1p_Info_TypeDef LPF_Current[2][4]; // 2组电机,每组4个电机,分别为lf rf lb rb

static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static referee_info_t *referee_data; // 用于获取裁判系统的数据

static Referee_Interactive_info_t
    ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap; // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb,
    *motor_rb; // left right forward back
static DJIMotorInstance *motor_rudder_lf, *motor_rudder_rf, *motor_rudder_lb,
    *motor_rudder_rb; // 舵轮电机
static DJIMotorInstance *wheel_motor[4];
static DJIMotorInstance *rudder_motor[4];

#ifdef CHASSIS_BOARD
_Static_assert(CHASSIS_ZERO_FORCE == 0 && CHASSIS_ROTATE == 1 &&
               CHASSIS_NO_FOLLOW == 2 && CHASSIS_FOLLOW_GIMBAL_YAW == 3,
               "Review the command guard when changing chassis modes");

typedef struct {
  Chassis_Ctrl_Cmd_s cmd;
  uint32_t rx_ms;
} ChassisFrame;

/* 2 ms producer, 1 ms motor task. Preserve STOP and invalid frames even when
 * they are followed by another command before the next motor iteration. */
#define CHASSIS_RX_DEPTH 4u
static ChassisFrame rx_queue[CHASSIS_RX_DEPTH];
static uint8_t rx_head, rx_count, rx_overflow;
static ChassisGuard guard;

typedef struct {
  ChassisFrame frame;
  uint32_t run_id;
} ChassisRequest;
typedef struct {
  float refs[8];
  uint32_t run_id;
  uint32_t source_ms;
} ChassisTargets;
static ChassisRequest current_request;
static ChassisTargets current_targets;

/* ISR owns the write side. The task masks interrupts only for a bounded copy. */
static void CaptureChassisFrame(const uint8_t *data, uint32_t rx_ms) {
  if (rx_count == CHASSIS_RX_DEPTH) {
    rx_overflow = 1;
    return;
  }
  ChassisFrame *slot = &rx_queue[(rx_head + rx_count) % CHASSIS_RX_DEPTH];
  memcpy(&slot->cmd, data, sizeof(slot->cmd));
  slot->rx_ms = rx_ms;
  rx_count++;
}

static int PopChassisFrame(ChassisFrame *frame) {
  int result = 0;
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (rx_overflow) {
    rx_overflow = rx_count = 0;
    result = -1;
  } else if (rx_count) {
    *frame = rx_queue[rx_head];
    rx_head = (rx_head + 1u) % CHASSIS_RX_DEPTH;
    rx_count--;
    result = 1;
  }
  __set_PRIMASK(mask);
  return result;
}
#endif

uint8_t ChassisMotorControlReady(uint8_t motors_ready) {
#ifdef CHASSIS_BOARD
  ChassisFrame frame;
  ChassisRequest next = current_request;  // motor task is the only writer
  for (unsigned i = 0; i < CHASSIS_RX_DEPTH; i++) {
    int result = PopChassisFrame(&frame);
    if (result < 0) ChassisGuardTrip(&guard);
    if (result <= 0) break;
    const Chassis_Ctrl_Cmd_s *cmd = &frame.cmd;
    uint8_t valid = ChassisCommandValid(cmd->chassis_mode, cmd->vx, cmd->vy, cmd->wz,
                                        cmd->offset_angle, cmd->gimbal_yaw, cmd->gimbal_yaw_spd);
    ChassisGuardReceive(&guard, frame.rx_ms, cmd->chassis_mode, valid, motors_ready);
    if (guard.running) {
      next.frame = frame;
      next.run_id = guard.run_id;
    }
  }
  uint32_t now_ms = HAL_GetTick();
  ChassisGuardPoll(&guard, now_ms, motors_ready);
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  ChassisTargets targets = current_targets;
  __set_PRIMASK(mask);
  uint8_t ready = ChassisGuardTargetsReady(&guard, now_ms, targets.run_id, targets.source_ms);
  if (ready) {
    for (unsigned i = 0; i < 8; i++) {
      if (!isfinite(targets.refs[i])) {
        ChassisGuardTrip(&guard);
        ready = 0;
        break;
      }
    }
  }
  if (!guard.running) memset(&next, 0, sizeof(next));
  mask = __get_PRIMASK();
  __disable_irq();
  current_request = next;
  __set_PRIMASK(mask);
  if (!ready) return 0;
  DJIMotorSetRef(motor_lf, targets.refs[0]);
  DJIMotorSetRef(motor_rf, targets.refs[1]);
  DJIMotorSetRef(motor_lb, targets.refs[2]);
  DJIMotorSetRef(motor_rb, targets.refs[3]);
  DJIMotorSetRef(motor_rudder_lf, targets.refs[4]);
  DJIMotorSetRef(motor_rudder_rf, targets.refs[5]);
  DJIMotorSetRef(motor_rudder_lb, targets.refs[6]);
  DJIMotorSetRef(motor_rudder_rb, targets.refs[7]);
  return 1;
#else
  return motors_ready;
#endif
}

static PIDInstance pid_power_limite_buffer;
static PID_Init_Config_s pid_power_limite;

static RC_ctrl_t *rc_data; // 遥控器数据,初始化时返回
/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;     // 将云台系的速度投影到底盘
static float big_yaw_wz;
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅
static float32_t wheel_angle[4];         // 6020目标角度
// 舵轮运动解算
#define RUDDER_INIT_ANGLE_lf -115.5f // 舵轮初始化角度   //120.1
#define RUDDER_INIT_ANGLE_rf 59.6f                     
#define RUDDER_INIT_ANGLE_lb -60.3//-116.7//58.9//117.9f
#define RUDDER_INIT_ANGLE_rb -119.4

#define DEG_TO_RAD   PI / 180.0f
#define  RAD_TO_DEG   180.0f / PI
static void RudderInit() {
  DJIMotorSetRef(motor_rudder_lf, RUDDER_INIT_ANGLE_lf);
  DJIMotorSetRef(motor_rudder_rf, RUDDER_INIT_ANGLE_rf);
  DJIMotorSetRef(motor_rudder_lb, RUDDER_INIT_ANGLE_lb);
  DJIMotorSetRef(motor_rudder_rb, RUDDER_INIT_ANGLE_rb);
}
void ChassisInit() {
  // RudderInit();
  pid_power_limite.Kp = 10;
  pid_power_limite.Ki = 0;
  pid_power_limite.MaxOut=10000;

  PIDInit(&pid_power_limite_buffer, &pid_power_limite);
  // 四个轮子的参数一样,改tx_id和反转标志位即可
  Motor_Init_Config_s chassis_wheel_motor_config = {
      .can_init_config.can_handle = &hcan2,
      .controller_param_init_config =
          {
              .speed_PID =
                  {
                      .Kp = 5, // 4.5
                      .Ki = 0, // 0
                      .Kd = 0, // 0
                      .IntegralLimit = 3000,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .MaxOut = 12000,
                  },
              .current_PID =
                  {
                      .Kp = 0.5, // 0.4
                      .Ki = 0,   // 0
                      .Kd = 0,
                      .IntegralLimit = 3000,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .MaxOut = 15000,
                  },
          },
      .controller_setting_init_config =
          {
              .angle_feedback_source = MOTOR_FEED,
              .speed_feedback_source = MOTOR_FEED,
              .outer_loop_type = SPEED_LOOP,
              .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
          },
      .motor_type = M3508,
  };

  Motor_Init_Config_s chassis_rudder_motor_config = {
      // 舵向电机配置
      .can_init_config.can_handle = &hcan1,
      .controller_param_init_config =
          {
              .angle_PID =
                  {
                      .Kp = 30, // 0.4
                      .Ki = 0,  // 0
                      .Kd = 0,
                      .IntegralLimit = 3000,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .MaxOut = 15000,
                  },
              .speed_PID =
                  {
                      .Kp = 10, // 4.5
                      .Ki = 0, // 0
                      .Kd = 0, // 0
                      .IntegralLimit = 3000,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .MaxOut = 12000,
                  },

          },
      .controller_setting_init_config =
          {
              .angle_feedback_source = MOTOR_FEED,
              .speed_feedback_source = MOTOR_FEED,
              .outer_loop_type = ANGLE_LOOP,
              .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
          },
      .motor_type = GM6020,

  };

  //  @todo:
  //  当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
  chassis_wheel_motor_config.can_init_config.tx_id = 4;
  chassis_wheel_motor_config.controller_setting_init_config.motor_reverse_flag =
      MOTOR_DIRECTION_NORMAL;
  motor_lf = PowerControlInit(&chassis_wheel_motor_config);
 

  chassis_wheel_motor_config.can_init_config.tx_id = 3;
  chassis_wheel_motor_config.controller_setting_init_config.motor_reverse_flag =
      MOTOR_DIRECTION_REVERSE;
  motor_rf = PowerControlInit(&chassis_wheel_motor_config);

  chassis_wheel_motor_config.can_init_config.tx_id = 2;
  chassis_wheel_motor_config.controller_setting_init_config.motor_reverse_flag =
      MOTOR_DIRECTION_NORMAL;
  motor_lb = PowerControlInit(&chassis_wheel_motor_config);

  chassis_wheel_motor_config.can_init_config.tx_id = 1;
  chassis_wheel_motor_config.controller_setting_init_config.motor_reverse_flag =
      MOTOR_DIRECTION_REVERSE;
  motor_rb = PowerControlInit(&chassis_wheel_motor_config);

  // 舵轮电机初始化
  chassis_rudder_motor_config.can_init_config.tx_id = 4;
  chassis_rudder_motor_config.controller_setting_init_config
      .motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
  motor_rudder_lf = PowerControlInit(&chassis_rudder_motor_config);

  chassis_rudder_motor_config.can_init_config.tx_id = 3;
  chassis_rudder_motor_config.controller_setting_init_config
      .motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
  motor_rudder_rf = PowerControlInit(&chassis_rudder_motor_config);

  chassis_rudder_motor_config.can_init_config.tx_id = 2;
  chassis_rudder_motor_config.controller_setting_init_config
      .motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
  motor_rudder_lb = PowerControlInit(&chassis_rudder_motor_config);

  chassis_rudder_motor_config.can_init_config.tx_id = 1;
  chassis_rudder_motor_config.controller_setting_init_config
      .motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
  motor_rudder_rb = PowerControlInit(&chassis_rudder_motor_config);

  // referee_data = UITaskInit(&huart10, &ui_data); //
  // 裁判系统初始化,会同时初始化UI
  referee_data = RefereeInit(&huart10);
  SuperCap_Init_Config_s cap_conf = {
      .can_config = {
          .can_handle = &hcan2,
          .tx_id = 0x302, // 超级电容默认接收id
          .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
      }};
  cap = SuperCapInit(&cap_conf); // 超级电容初始化

  // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
  Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

  CANComm_Init_Config_s comm_conf = {
      .can_config =
          {
              .can_handle = &hcan3,
              .tx_id = 0x311,
              .rx_id = 0x312,
          },
      .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
      .send_data_len = sizeof(Chassis_Upload_Data_s),
      .on_frame = CaptureChassisFrame,
      .assembly_timeout_ms = CHASSIS_COMMAND_TIMEOUT_MS,
  };
  chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                        // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
  chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
  chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

#define LF_CENTER                                                              \
  ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE -              \
    CENTER_GIMBAL_OFFSET_Y) *                                                  \
   DEGREE_2_RAD)
#define RF_CENTER                                                              \
  ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE -              \
    CENTER_GIMBAL_OFFSET_Y) *                                                  \
   DEGREE_2_RAD)
#define LB_CENTER                                                              \
  ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE +              \
    CENTER_GIMBAL_OFFSET_Y) *                                                  \
   DEGREE_2_RAD)
#define RB_CENTER                                                              \
  ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE +              \
    CENTER_GIMBAL_OFFSET_Y) *                                                  \
   DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void MecanumCalculate() {
  vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
  vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
  vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
  vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}

/**
 * @brief  找出两角的较小差值
 * @param  角1，角2
 * @retval
 * @attention
 */
float32_t Find_min_Angle(int16_t angle1, float32_t angle2) {
  float32_t err;
  err = (float32_t)angle1 - angle2;
  if (abs(err) > 4096) {
    err = 8192 - abs(err);
  }
  return err;
}

void AngleLoop_f(float *angle, float max) {
  if (!isfinite(*angle)) { // 处理 NaN/Inf
    *angle = 0.0f;
    return;
  }

  // 将 angle 规范到 (-max/2, max/2]
  float half = max * 0.5f;
  // 将范围先平移到 [0, max) 再减回到 (-max/2, max/2]
  float tmp = fmodf((*angle) + half, max); // fmodf 保留符号
  if (tmp < 0.0f)
    tmp += max;
  *angle = tmp - half;
}

void AngleLoop_int(int16_t *angle, int16_t max) {
  while ((*angle < -(max / 2)) || (*angle > (max / 2))) {
    if (*angle < -(max / 2)) {
      *angle += max;
    } else if (*angle > (max / 2)) {
      *angle -= max;
    }
  }
}
// 改进的角度回环函数（度）
void AngleLoop_f_degrees(float *angle, float max_degrees) {
  if (max_degrees <= 0)
    return;

  float half_max = max_degrees / 2.0f;

  // 一次性计算，避免循环
  if (*angle > half_max) {
    *angle = fmodf(*angle + half_max, max_degrees) - half_max;
  } else if (*angle < -half_max) {
    *angle = fmodf(*angle + half_max, max_degrees) - half_max;
    if (*angle < -half_max) {
      *angle += max_degrees;
    }
  }
}

#define COS45 0.70710678f
#define SIN45 0.70710678f
#define ANGLE_TO_ECD 22.75555556f // 8192 / 360 = 22.755...
#define DEG_TO_RAD 0.017453292f   // π/180
#define RAD_TO_DEG 57.2957795f    // 180/π

float drct_wheel[4];
// 决定轮向电机正反转

float Rudder_calc_diff(float current_deg, float target_deg, float *drct_out) 
{
  float cur = fmodf(current_deg + 360.0f, 360.0f);
  float tar = fmodf(target_deg + 360.0f, 360.0f);

  float diff = tar - cur;
  if (diff > 180)
    diff -= 360;
  if (diff < -180)
    diff += 360;

  // 判断是否反向
  if (fabs(diff) > 90.0f) {
    diff = (diff > 0) ? diff - 180.0f : diff + 180.0f;
    *drct_out = -1.0f;
  } else {
    *drct_out = 1.0f;
  }
  return diff;
}

#define Radius 0.285f                 // 底盘半径
static float32_t wheel_angle_last[4]; // 上次舵轮目标角度
float64_t atan_angle[4];
int16_t angle_temp;
float reverflag = 1.0;
float32_t wheel_angle_change[4]; // 舵轮目标角度
static void RudderCalculate() {  // 计算每个舵向电机目标角度

  float32_t vx = chassis_vx;
  float32_t vy = chassis_vy;
  float32_t wz = chassis_cmd_recv.wz; //-   可能需要单位转化，rad/s->m/s->deg/s

  // 获取当前电机编码器值并转换为角度
  float32_t current_angle[4] = {motor_rudder_lf->measure.total_angle,
                                motor_rudder_rf->measure.total_angle,
                                motor_rudder_lb->measure.total_angle,
                                motor_rudder_rb->measure.total_angle};

  // 检查是否停止
  if ((chassis_vx == 0) && (chassis_vy == 0) && (wz == 0)) {
    // 保持上次角度
    for (int i = 0; i < 4; i++) {
      atan_angle[i] = wheel_angle_last[i];
    }
  } else {

    wheel_angle_change[0] =
        atan2f(-vy - wz * Radius * COS45 * 3000/PI, vx - wz * Radius * SIN45 * 3000/PI) *
            RAD_TO_DEG +
        RUDDER_INIT_ANGLE_lf;
    wheel_angle_change[1] =
        atan2f(-vy - wz * Radius * COS45 * 3000/PI, vx + wz * Radius * SIN45 * 3000/PI) *
            RAD_TO_DEG +
        RUDDER_INIT_ANGLE_rf;
    wheel_angle_change[2] =
        atan2f(-vy + wz * Radius * COS45 * 3000/PI, vx - wz * Radius * SIN45 * 3000/PI) *
            RAD_TO_DEG +
        RUDDER_INIT_ANGLE_lb;
    wheel_angle_change[3] =
        atan2f(-vy + wz * Radius * COS45 * 3000/PI, vx + wz * Radius * SIN45 * 3000/PI) *
            RAD_TO_DEG +
        RUDDER_INIT_ANGLE_rb;

    wheel_angle[0] =
        motor_rudder_lf->measure.total_angle +
        Rudder_calc_diff(motor_rudder_lf->measure.angle_single_round,
                         wheel_angle_change[0], &drct_wheel[0]);
    wheel_angle[1] =
        motor_rudder_rf->measure.total_angle +
        Rudder_calc_diff(motor_rudder_rf->measure.angle_single_round,
                         wheel_angle_change[1], &drct_wheel[1]);
    wheel_angle[2] =
        motor_rudder_lb->measure.total_angle +
        Rudder_calc_diff(motor_rudder_lb->measure.angle_single_round,
                         wheel_angle_change[2], &drct_wheel[2]);
    wheel_angle[3] =
        motor_rudder_rb->measure.total_angle +
        Rudder_calc_diff(motor_rudder_rb->measure.angle_single_round,
                         wheel_angle_change[3], &drct_wheel[3]);
  }

  for (uint8_t i = 0; i < 4; i++) {
    wheel_angle_last[i] = wheel_angle[i];
  }
}

static void wheelCalculate() {
  // 计算轮向电机的目标速度，单位deg/s
  float t1, t2;

  // LF
  t1 = -chassis_vy - chassis_cmd_recv.wz * Radius * COS45 * 3000/PI;
  t2 = chassis_vx - chassis_cmd_recv.wz * Radius * SIN45 * 3000/PI;
  arm_sqrt_f32(t1 * t1 + t2 * t2, &vt_lf);

  // RF
  t1 = -chassis_vy - chassis_cmd_recv.wz * Radius * COS45 * 3000/PI;
  t2 = chassis_vx + chassis_cmd_recv.wz * Radius * SIN45 * 3000/PI;
  arm_sqrt_f32(t1 * t1 + t2 * t2, &vt_rf);

  // LB
  t1 = -chassis_vy + chassis_cmd_recv.wz * Radius * COS45 * 3000/PI;
  t2 = chassis_vx - chassis_cmd_recv.wz * Radius * SIN45 * 3000/PI;
  arm_sqrt_f32(t1 * t1 + t2 * t2, &vt_lb);

  // RB
  t1 = -chassis_vy + chassis_cmd_recv.wz * Radius * COS45 * 3000/PI;
  t2 = chassis_vx + chassis_cmd_recv.wz * Radius * SIN45 * 3000/PI;
  arm_sqrt_f32(t1 * t1 + t2 * t2, &vt_rb);
  vt_lf *= drct_wheel[0];
  vt_rf *= drct_wheel[1];
  vt_lb *= drct_wheel[2];
  vt_rb *= drct_wheel[3];
}

static void AGV_motorCalculate() {

  RudderCalculate(); // 舵轮电机目标角度计算
  wheelCalculate();  // 轮向电机目标速度计算
}
#include "power_control.h"
void chassis_power_control(float* final_I_out) {

    // ================== 1. 电机指针绑定 ==================
    wheel_motor[0] = motor_lf;
    wheel_motor[1] = motor_rf;
    wheel_motor[2] = motor_lb;
    wheel_motor[3] = motor_rb;

    rudder_motor[0] = motor_rudder_lf;
    rudder_motor[1] = motor_rudder_rf;
    rudder_motor[2] = motor_rudder_lb;
    rudder_motor[3] = motor_rudder_rb;

    // ================== 2. 构造输入数组 ==================
    int16_t driveCurrent[4];
    int16_t driveSpeed[4];
    int16_t rudderCurrent[4];
    int16_t rudderSpeed[4];

    for (int i = 0; i < 4; i++) {
        // 当前PID输出电流
        driveCurrent[i]  = wheel_motor[i]->motor_controller.speed_PID.Output;
        rudderCurrent[i] = rudder_motor[i]->motor_controller.speed_PID.Output;

        // 当前电机转速
        driveSpeed[i]  = wheel_motor[i]->measure.speed_aps/6;      //需要rpm
        rudderSpeed[i] = rudder_motor[i]->measure.speed_aps/6;     //需要rpm
    }

    // ================== 3. 获取功率限制 ==================
    float power_buffer = referee_data->PowerHeatData.chassis_power_buffer;
    float max_power    = referee_data->GameRobotState.chassis_power_limit;

    uint16_t UserPower;

    if (power_buffer < 40.0f) {
        UserPower = max_power * (power_buffer / 40.0f);
    } else {
        UserPower = max_power;
    }

    // ================== 4. 调用你那套功率控制 ==================
    float ratio = Power_Fun.power_control(
        driveCurrent,
        driveSpeed,
        rudderCurrent,
        rudderSpeed,
        UserPower
    );

    // ================== 5. 写回电流（核心！！！）==================
    for (int i = 0; i < 4; i++) {
        wheel_motor[i]->motor_controller.speed_PID.Output = driveCurrent[i];
        rudder_motor[i]->motor_controller.speed_PID.Output = rudderCurrent[i];
    }

    // ================== 6. 输出给CAN发送 ==================
    for (int i = 0; i < 4; i++) {
        final_I_out[i]     = driveCurrent[i];
        final_I_out[i + 4] = rudderCurrent[i];
    }
}


//   static float32_t chassis_power = 0.0f;        // 当前底盘实时功率（裁判系统反馈）
//   static float32_t chassis_power_buffer = 0.0f; // 当前功率缓冲值（buffer）
//   uint16_t max_power_limit = 80;   // 裁判系统给的最大功率限制
//   float32_t chassis_max_power = 0; // 最终底盘允许的最大输出功率
//     float input_power = 0;           // 给超级电容充电的输入功率
//   float initial_wheel_give_power[4];  // 四个轮向电机的原始计算功率
//   float initial_rudder_give_power[4]; // 四个舵轮电机的原始计算功率


//   static float32_t toque_coefficient = 1.99688994e-6f;          // 力矩系数（由电流、减速比、效率等换算得出）
//   static float32_t toque_coefficient_rudder =(0.741f/9.55f)*(3.0f/16384.0f) ; // 舵轮力矩系数（由电流、减速比、效率等换算得出）
  
//   static float32_t a = 3.0e-07;      // 功率模型二次项系数（电流平方项）
//   static float32_t k2 = 1.95e-07;    // 转速平方损耗项
//   static float32_t constant = 2.2f; // 常数功耗（电机基础损耗）

//   static float32_t a_6020 =1.23e-07f;      // 功率模型二次项系数（电流平方项）
//   static float32_t k2_6020 = 0.9e-7f;    // 转速平方损耗项

//   //   float Power_K_0_3508 = 0.0171687401695532f;
//   //   float Power_K_1_3508 = 0.00004319062337601348f;
//   //   float Power_K_2_3508 = 0.12785662198126574f;
//   //   float Power_A_3508 = 1.598658371452403f;

//   //  float Power_K_0_6020 = 0.8130f;
//   //   float Power_K_1_6020 = -0.0005f;
//   //   float Power_K_2_6020 = 6.0021f;
//   //   float Power_A_6020 = 1.3715f;
    
//   float32_t scaled_wheel_give_power[4];  // 限幅后的轮向功率
//   float32_t scaled_rudder_give_power[4]; // 限幅后的舵轮功率
  
//   float power_caculate;
// float power_caculate_wheel;
// float power_caculate_rudder;
//  void chassis_power_control(float*final_I_out) {

//   float initial_total_power = 0; // 总功率
//    float initial_wheel_total_power = 0;  // 四个轮向电机原始总功率
//   float initial_rudder_total_power = 0; // 四个舵轮电机原始总功率 
//   wheel_motor[0] = motor_lf;
//   wheel_motor[1] = motor_rf;
//   wheel_motor[2] = motor_lb;
//   wheel_motor[3] = motor_rb;
//   rudder_motor[0] = motor_rudder_lf;
//   rudder_motor[1] = motor_rudder_rf;
//   rudder_motor[2] = motor_rudder_lb;
//   rudder_motor[3] = motor_rudder_rb;

//   chassis_power = referee_data->PowerHeatData.chassis_power;
//   chassis_power_buffer =
//       referee_data->PowerHeatData
//           .chassis_power_buffer; // 从裁判系统读取当前底盘功率和buffer能量

//   PIDCalculate(&pid_power_limite_buffer, chassis_power_buffer,
//                30); // buffer能量控制，目标值30J



//   input_power = max_power_limit - pid_power_limite_buffer.Output;
//   // 计算输入给电容的功率（通过buffer调节）

//   /*暂时没有超级电容*/

//   chassis_max_power = input_power;
//   // 电容没电时只能按裁判功率运行

//   // 计算每个电机的理论功率    //舵向加轮向
//   for (uint8_t i = 0; i < 4; i++) {

//     // 轮向
//     initial_wheel_give_power[i] =
//         wheel_motor[i]->motor_controller.speed_PID.Output * toque_coefficient *
//             wheel_motor[i]->measure.speed_aps*(2*3)/60 // 力矩 × 转速 = 机械功率
//         + k2 * wheel_motor[i]->measure.speed_aps*(2*3)/60
//          * wheel_motor[i]->measure.speed_aps*(2*3)/60 // 转速平方损耗
//         + a * wheel_motor[i]->motor_controller.speed_PID.Output *
//               wheel_motor[i]->motor_controller.speed_PID.Output // 电流平方铜耗
//         + constant;                    
//                                  // 基础损耗
//     initial_rudder_give_power[i] =
//          toque_coefficient_rudder * rudder_motor[i]->motor_controller.speed_PID.Output *
//             rudder_motor[i]->measure.speed_aps*(2*3)/60// 力矩 × 转速 = 机械功率
//         + k2_6020 * rudder_motor[i]->measure.speed_aps *(2*3)/60*
//               rudder_motor[i]->measure.speed_aps*(2*3)/60 // 转速平方损耗
//         + a_6020 * rudder_motor[i]->motor_controller.speed_PID.Output *
//               rudder_motor[i]->motor_controller.speed_PID.Output // 电流平方铜耗
//         + constant;                                              // 基础损耗

//     // initial_wheel_give_power[i] =
//     //     Power_K_0_3508 *wheel_motor[i]->motor_controller.speed_PID.Output * 
//     //         wheel_motor[i]->measure.speed_aps // 力矩 × 转速 = 机械功率
//     //     + Power_K_1_3508 * wheel_motor[i]->measure.speed_aps *
//     //           wheel_motor[i]->measure.speed_aps // 转速平方损耗
//     //     + Power_K_2_3508 * wheel_motor[i]->motor_controller.speed_PID.Output *
//     //           wheel_motor[i]->motor_controller.speed_PID.Output // 电流平方铜耗
//     //     + Power_A_3508;                                             // 基础损耗


//     // // 舵向
//     // initial_rudder_give_power[i] =
//     //      Power_K_0_6020 *rudder_motor[i]->motor_controller.speed_PID.Output *
//     //         rudder_motor[i]->measure.speed_aps// 力矩 × 转速 = 机械功率
//     //     + Power_K_1_6020 * rudder_motor[i]->measure.speed_aps *
//     //           rudder_motor[i]->measure.speed_aps  // 转速平方损耗
//     //     + Power_K_2_6020 * rudder_motor[i]->motor_controller.speed_PID.Output *
//     //           rudder_motor[i]->motor_controller.speed_PID.Output // 电流平方铜耗
//     //     + Power_A_6020;                                              // 基础损耗

//     if (initial_wheel_give_power[i] < 0) // 负功率不计入（回馈功率忽略）
//       continue;

//     initial_wheel_total_power += initial_wheel_give_power[i];

//     if (initial_rudder_give_power[i] < 0) // 负功率不计入（回馈功率忽略）
//       continue;

//     initial_rudder_total_power += initial_rudder_give_power[i];

//   }
//    // 统计总功率
//     initial_total_power =
//     initial_wheel_total_power + initial_rudder_total_power;

// power_caculate=initial_total_power;
// power_caculate_wheel=initial_wheel_total_power;
// power_caculate_rudder=initial_rudder_total_power;


//   // 如果总功率超过最大允许功率
//   if (initial_total_power > chassis_max_power) {
//     float rudder_limit = chassis_max_power * 0.4f;
//     float wheel_limit;

//     float rudder_scale = 1.0f;
//     float wheel_scale = 1.0f;

//     // ================== 先处理舵轮 ==================
//     if (initial_rudder_total_power > rudder_limit) {
//       rudder_scale = rudder_limit / initial_rudder_total_power;
//       wheel_limit = chassis_max_power - rudder_limit;
//     } else {
//       wheel_limit = chassis_max_power - initial_rudder_total_power;
//     }

//     // ================== 再处理轮向 ==================
//     if (initial_wheel_total_power > wheel_limit) {
//       wheel_scale = wheel_limit / initial_wheel_total_power;
//     }

//     // ================== 应用缩放 ==================
//     for (uint8_t i = 0; i < 4; i++) {
//       scaled_wheel_give_power[i] = initial_wheel_give_power[i] * wheel_scale;

//       scaled_rudder_give_power[i] = initial_rudder_give_power[i] * rudder_scale;
//     }

//     // ================== 轮向反推 ==================
//     for (uint8_t i = 0; i < 4; i++) {
//       if (scaled_wheel_give_power[i] <= 0)
//         continue;

//       float32_t speed = wheel_motor[i]->measure.speed_aps*(2*3)/60; // 转速转换为弧度
//       float32_t original_current =
//           wheel_motor[i]->motor_controller.speed_PID.Output;

//       float32_t b = toque_coefficient * speed;
//       float32_t c = k2 * speed * speed - scaled_wheel_give_power[i] + constant;
 
//       float32_t inside = b * b - 4 * a * c;

//       if (inside < 0)
//         continue;

//       float32_t sqrt_val = sqrtf(inside);
//       float32_t new_current;

//       if (original_current > 0)
//         new_current = (-b + sqrt_val) / (2 * a);
//       else
//         new_current = (-b - sqrt_val) / (2 * a);

//       if (new_current > 16000)
//         new_current = 16000;
//       if (new_current < -16000)
//         new_current = -16000;

//       wheel_motor[i]->motor_controller.speed_PID.Output = new_current;
//     }

//     // ================== 舵轮反推 ==================
//     for (uint8_t i = 0; i < 4; i++) {
//       if (scaled_rudder_give_power[i] <= 0)
//         continue;

//       float32_t speed = rudder_motor[i]->measure.speed_aps*(2*3)/60; // 转速转换为弧度
//       float32_t original_current =
//           rudder_motor[i]->motor_controller.speed_PID.Output;

//       float32_t b = toque_coefficient_rudder * speed;
//       float32_t c = k2_6020 * speed * speed - scaled_rudder_give_power[i] + constant;

//       float32_t inside = b * b - 4 * a_6020 * c;

//       if (inside < 0)
//         continue;

//       float32_t sqrt_val = sqrtf(inside);
//       float32_t new_current;

//       if (original_current > 0)
//         new_current = (-b + sqrt_val) / (2 * a);
//       else
//         new_current = (-b - sqrt_val) / (2 * a);

//       if (new_current > 16000)
//         new_current = 16000;
//       if (new_current < -16000)
//         new_current = -16000;

//       rudder_motor[i]->motor_controller.speed_PID.Output = new_current;
//     }
  
// for (uint8_t i = 0; i < 4; i++) {
//     if (wheel_motor[i]->motor_type == M3508) {
//         final_I_out[i] = wheel_motor[i]->motor_controller.speed_PID.Output;
//     } else if (rudder_motor[i]->motor_type == GM6020) {
//         final_I_out[i + 4] = rudder_motor[i]->motor_controller.speed_PID.Output;
//     }
// }

//   }
  
// }


/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
int yccl = 0;
int chasss_i = 0;

static void LimitChassisOutput(uint32_t run_id, uint32_t source_ms) {
  // 功率限制待添加
  referee_data->PowerHeatData.chassis_power;
  referee_data->PowerHeatData.chassis_power_buffer;

  if (chasss_i == 0) {

    wheel_angle[0] = RUDDER_INIT_ANGLE_lf;
    wheel_angle[1] = RUDDER_INIT_ANGLE_rf;
    wheel_angle[2] = RUDDER_INIT_ANGLE_lb;
    wheel_angle[3] = RUDDER_INIT_ANGLE_rb;
    chasss_i = 1;
  };

  // 电机参考输入设定
#ifdef CHASSIS_BOARD
  ChassisTargets targets = {
    .refs = {vt_lf * 19 * 1.5, vt_rf * 19 * 1.5, vt_lb * 19 * 1.5, vt_rb * 19 * 1.5,
             wheel_angle[0], wheel_angle[1], wheel_angle[2], wheel_angle[3]},
    .run_id = run_id,
    .source_ms = source_ms
  };
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  current_targets = targets;
  __set_PRIMASK(mask);
#else
  DJIMotorSetRef(motor_lf, vt_lf * 19 * 1.5);
  DJIMotorSetRef(motor_rf, vt_rf * 19 * 1.5);
  DJIMotorSetRef(motor_lb, vt_lb * 19 * 1.5);
  DJIMotorSetRef(motor_rb, vt_rb * 19 * 1.5);
  DJIMotorSetRef(motor_rudder_lf, wheel_angle[0]);
  DJIMotorSetRef(motor_rudder_rf, wheel_angle[1]);
  DJIMotorSetRef(motor_rudder_lb, wheel_angle[2]);
  DJIMotorSetRef(motor_rudder_rb, wheel_angle[3]);
#endif

}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed() {
  // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
  // chassis_feedback_data.vx vy wz =
  //  ..
}

/* 机器人底盘控制核心任务 */
void ChassisTask() {
  uint32_t run_id = 0, source_ms = 0;

#ifdef ONE_BOARD
  SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  ChassisRequest request = current_request;
  __set_PRIMASK(mask);
  chassis_cmd_recv = request.frame.cmd;
  run_id = request.run_id;
  source_ms = request.frame.rx_ms;
#endif // CHASSIS_BOARD

// chassis_cmd_recv.chassis_mode = CHASSIS_ROTATE;

#ifdef ONE_BOARD
  if (chassis_cmd_recv.chassis_mode ==
      CHASSIS_ZERO_FORCE) { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
    DJIMotorStop(motor_lf);
    DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb);
    DJIMotorStop(motor_rb);
    DJIMotorStop(motor_rudder_lf);
    DJIMotorStop(motor_rudder_rf);
    DJIMotorStop(motor_rudder_lb);
    DJIMotorStop(motor_rudder_rb);
  } else { // 正常工作
    DJIMotorEnable(motor_lf);
    DJIMotorEnable(motor_rf);
    DJIMotorEnable(motor_lb);
    DJIMotorEnable(motor_rb);
    DJIMotorEnable(motor_rudder_lf);
    DJIMotorEnable(motor_rudder_rf);
    DJIMotorEnable(motor_rudder_lb);
    DJIMotorEnable(motor_rudder_rb);
  }
#endif

 
   chassis_vx = chassis_cmd_recv.vx;
   chassis_vy = chassis_cmd_recv.vy;
   big_yaw_wz = chassis_cmd_recv.gimbal_yaw_spd;
   chassis_feedback_data.ins_wz = Chassis_IMU_data->Gyro[2];
  // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
  // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
  static float sin_theta, cos_theta;
   cos_theta = arm_cos_f32(-(Chassis_IMU_data->Yaw) * DEGREE_2_RAD);
   sin_theta = -arm_sin_f32(-(Chassis_IMU_data->Yaw) * DEGREE_2_RAD);
   cos_theta = arm_cos_f32(-(Chassis_IMU_data->Yaw) * DEGREE_2_RAD);
   sin_theta = -arm_sin_f32(-(Chassis_IMU_data->Yaw) * DEGREE_2_RAD);
   

  // 根据控制模式设定旋转速度
  switch (chassis_cmd_recv.chassis_mode) {
  case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
      chassis_vx = chassis_cmd_recv.vx;
      chassis_vy = chassis_cmd_recv.vy;
      chassis_cmd_recv.wz = 0;
      //chassis_cmd_recv.wz = (-4.0f * Chassis_IMU_data->Yaw) * DEG_TO_RAD;//-1.5
      //if(chassis_cmd_recv.wz > 160 * DEG_TO_RAD) chassis_cmd_recv.wz = 160 * DEG_TO_RAD;
      //if(chassis_cmd_recv.wz < -160 * DEG_TO_RAD) chassis_cmd_recv.wz = -160 * DEG_TO_RAD;
      //if(Chassis_IMU_data->Yaw < 3 && Chassis_IMU_data->Yaw > -(3))
      // chassis_cmd_recv.wz = 0;
      //chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
      //chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
//      chassis_cmd_recv.wz=rc_data[TEMP].rc.rocker_l_/660*20;
    break;
  case CHASSIS_FOLLOW_GIMBAL_YAW: //
    // 跟随云台,不单独设置pid,以误差角度平方为速度输出
    chassis_cmd_recv.wz = (-4.0f * chassis_cmd_recv.offset_angle) * DEG_TO_RAD;//-1.5
/*
    if(chassis_cmd_recv.wz > 0 && chassis_cmd_recv.wz < 15) 
    {
      chassis_cmd_recv.wz += 15;
    }
    if(chassis_cmd_recv.wz < 0 && chassis_cmd_recv.wz > -15)
    {
      chassis_cmd_recv.wz += -15;
    }  
*/
                         
    if(chassis_cmd_recv.wz > 160 * DEG_TO_RAD) chassis_cmd_recv.wz = 160 * DEG_TO_RAD;
    if(chassis_cmd_recv.wz < -160 * DEG_TO_RAD) chassis_cmd_recv.wz = -160 * DEG_TO_RAD;
    if(chassis_cmd_recv.offset_angle < 2 && chassis_cmd_recv.offset_angle > -(2))
       chassis_cmd_recv.wz = 0;
    break;
  case CHASSIS_ROTATE: //
    // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
    chassis_cmd_recv.wz = 100 * DEG_TO_RAD;

//    cos_theta = arm_cos_f32((Chassis_IMU_data->Yaw + 0.08 * 100) * DEGREE_2_RAD);
//   sin_theta = -arm_sin_f32((Chassis_IMU_data->Yaw + 0.08 * 100) * DEGREE_2_RAD);
//    cos_theta = arm_cos_f32((Chassis_IMU_data->Yaw + 0.08 * 100) * DEGREE_2_RAD);
//    sin_theta = -arm_sin_f32((Chassis_IMU_data->Yaw + 0.08 * 100) * DEGREE_2_RAD);
//    chassis_vx = chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
//    chassis_vy = chassis_cmd_recv.vx * sin_theta - chassis_cmd_recv.vy * cos_theta;
    break;
  default:
    break;
  }

  // 根据控制模式进行正运动学解算,计算底盘输出
  // MecanumCalculate();
  AGV_motorCalculate();

  // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
  LimitChassisOutput(run_id, source_ms);

  // 根据电机的反馈速度和IMU(如果有)计算真实速度
  EstimateSpeed();

  // // 获取裁判系统数据
  // 建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
  // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue ,
  // 1:red chassis_feedback_data.enemy_color =
  // referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
  // //
  // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
  // chassis_feedback_data.bullet_speed =
  // referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
  // chassis_feedback_data.rest_heat =
  // referee_data->PowerHeatData.shooter_heat0;


//USART_Vofa_Justfloat_Transmit(chassis_vx,
//                              chassis_vy,
//                              motor_rudder_lb->measure.temperature,
//                              motor_rudder_lb->measure.angle_single_round,
//                              motor_rudder_lb->measure.total_angle,
//                              motor_rudder_lb->measure.speed_aps,
//                              motor_rudder_lb->measure.ecd);





  // 推送反馈消息
#ifdef ONE_BOARD
  PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
  CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
