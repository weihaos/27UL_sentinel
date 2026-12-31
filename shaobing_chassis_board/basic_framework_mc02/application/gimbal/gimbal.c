#include "gimbal.h"
#include "DM_INS.h"
#include "LK6010.h"
#include "bmi088.h"
#include "bsp_can.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "general_def.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *pitch_motor;
static LKMotorInstance *big_yaw_motor;
static DJIMotorInstance *small_yaw_motor;
static DMIMUInstance *dm_imu; // 小yaw达妙陀螺仪

static Publisher_t *gimbal_pub;  // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub; // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

void GimbalInit() {
  gimba_IMU_data =
      INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

  Motor_Init_Config_s big_yaw_config = {
      .can_init_config =
          {
              .can_handle = &hcan1,
              .tx_id = 1,
          },
      .controller_param_init_config =
          {
              .angle_PID =
                  {
                      .Kp = 15, // 8
                      .Ki = 0.5,
                      .Kd = 0.5,
                      .DeadBand = 0.1,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .IntegralLimit = 100,

                      .MaxOut = 500,
                  },
              .speed_PID =
                  {
                      .Kp = 5, // 50
                      .Ki = 0, // 200
                      .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .IntegralLimit = 3000,
                      .MaxOut = 20000,
                  },
              .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
              // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
              .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
          },
      .controller_setting_init_config =
          {
              .angle_feedback_source = MOTOR_FEED,
              .speed_feedback_source = MOTOR_FEED,
              .outer_loop_type = ANGLE_LOOP,
              .close_loop_type = ANGLE_LOOP,
              .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
          },
      .motor_type = LK6010};

  Motor_Init_Config_s small_yaw_config = {
      .can_init_config =
          {
              .can_handle = &hcan1,
              .tx_id = 3,
          },
      .controller_param_init_config =
          {
              .angle_PID =
                  {
                      .Kp = 10, // 10
                      .Ki = 0,
                      .Kd = 0,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .IntegralLimit = 100,
                      .MaxOut = 500,
                  },
              .speed_PID =
                  {
                      .Kp = 50,  // 50
                      .Ki = 350, // 350
                      .Kd = 0,   // 0
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                      .IntegralLimit = 2500,
                      .MaxOut = 20000,
                  },
              .other_angle_feedback_ptr =
                  &gimba_IMU_data->Pitch, // 需要修改為小yaw
              // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
              .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
          },
      .controller_setting_init_config =
          {
              .angle_feedback_source = OTHER_FEED,
              .speed_feedback_source = OTHER_FEED,
              .outer_loop_type = ANGLE_LOOP,
              .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
              .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
          },
      .motor_type = GM6020,
  };

  Motor_Init_Config_s pitch_config = {
      .can_init_config =
          {
              .can_handle = &hcan1,
              .tx_id = 0x20, // can_id
              .rx_id = 0x21, // master_id
          },
      .controller_param_init_config =
          {
              .DM_MIT_Kp = 1.0f,
              .DM_MIT_Kd = 0.04f,
              .angle_PID =
                  {
                      .Kp = 0.3, // 0.31
                      .Ki = 3,   // 1
                      .Kd = 0,   // 0.001
                      .MaxOut = 500,
                      // .CoefA = 0.3,
                      // .CoefB = 0.2,
                      .IntegralLimit = 100,
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement,
                  },
              .speed_PID =
                  {
                      .Kp = 2, // 4.8
                      .Ki = 0, // 0
                      .Kd = 0, // 0.01
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                                 PID_Derivative_On_Measurement |
                                 PID_ChangingIntegrationRate,
                      .MaxOut = 53, // 53
                      .IntegralLimit = 2500,
                      .MaxOut = 20000,
                      .CoefA = 5, // 变速积分
                      .CoefB = 1,
                  },

              .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
              // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
              .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
          },
      .controller_setting_init_config =
          {
              .angle_feedback_source = OTHER_FEED,
              .speed_feedback_source = OTHER_FEED,
              .outer_loop_type = ANGLE_LOOP,
              .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
              .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
              .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
          },
      .motor_type = DMMotor,
  };

  DMIMU_Init_Config_s dm_imu_config = {
      .can_init_config = {
        .can_handle = &hcan1, 
        .tx_id = 0x22, 
        .rx_id = 0x23
    },
  };

  // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
  big_yaw_motor = LKMotorInit(&big_yaw_config);
  pitch_motor = MITMotorInit(&pitch_config);
  small_yaw_motor = DJIMotorInit(&small_yaw_config);

  dm_imu = DMIMUInit(&dm_imu_config);
  
DMIMUSetActiveMode(dm_imu);
DMIMUSetActivePeriod(dm_imu, 2);   // 2 ms
DMIMUEnableAccelGyroEuler(dm_imu);
//达妙陀螺仪初始化
  gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
  gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

int ycl = 0;
static float last_pitch_cmd = 0.0f;
static float Update_pitch_cmd = 0.0f;

void Gimbal_Pitch_Compensation() { // pitch轴计算控制
  float pitch_angle_now = gimba_IMU_data->Pitch;
  float pitch_Cmd = ycl; // gimbal_cmd_recv.pitch;
  float cmd_delta = pitch_Cmd - last_pitch_cmd;

  // 基础最大变化量
  float max_delta = 0.5f;
  // 在上下限位置减小变化量
  if (pitch_angle_now > 12.0f || pitch_angle_now < -12.0f) {
    max_delta = 0.2f;
  }

  // 限幅
  if (cmd_delta > max_delta) {
    cmd_delta = max_delta;
  } else if (cmd_delta < -max_delta) {
    cmd_delta = -max_delta;
  }

  // 更新最终命令
  Update_pitch_cmd = last_pitch_cmd + cmd_delta;
  last_pitch_cmd = Update_pitch_cmd;

  DMMotorSetMITAngle(pitch_motor, Update_pitch_cmd);
}
float yaw_cmd;
void Gimbal_big_Yaw_Compensation() { // 大yaw轴计算控制
  LKMotor_Measure_t LK6010_measure;

  yaw_cmd = gimbal_cmd_recv.big_yaw;
  float now_big_yaw_angle = LK6010_measure.ecd;
  float now_big_yaw_speed = LK6010_measure.speed_rads;

  float yaw_error = yaw_cmd - now_big_yaw_angle;
  float yaw_error_rate = now_big_yaw_speed;

  LKMotorSetRef(big_yaw_motor, yaw_cmd);
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask() {

  // 获取云台控制数据
  // 后续增加未收到数据的处理
  SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

  // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
  // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
  switch (gimbal_cmd_recv.gimbal_mode) {
  // 停止
  case GIMBAL_ZERO_FORCE:
    LKMotorStop(big_yaw_motor);
    DMMotorStop(pitch_motor);
    DJIMotorStop(small_yaw_motor);
    break;
  // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
  case GIMBAL_GYRO_MODE: // 后续只保留此模式
    LKMotorEnable(big_yaw_motor);
    DJIMotorEnable(small_yaw_motor);
    DMMotorEnable(pitch_motor);
    // DJIMotorChangeFeed(small_yaw_motor, ANGLE_LOOP, OTHER_FEED);
    // DJIMotorChangeFeed(small_yaw_motor, SPEED_LOOP, OTHER_FEED);
    DJIMotorSetRef(
        small_yaw_motor,
        gimbal_cmd_recv.small_yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
    LKMotorSetRef(big_yaw_motor, gimbal_cmd_recv.big_yaw);
    // DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
    Gimbal_Pitch_Compensation();

    break;
  // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
  case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
    break;
  case GIMBAL_AIM_MODE: // 视觉模式,底盘和云台分离,云台跟随视觉目标,一般用于自动巡航/自动跟踪
    LKMotorEnable(big_yaw_motor);
    DJIMotorEnable(small_yaw_motor);
    DMMotorEnable(pitch_motor);

    LKMotorSetRef(big_yaw_motor, gimbal_cmd_recv.big_yaw);
    DJIMotorSetRef(
        small_yaw_motor,
        gimbal_cmd_recv.small_yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
    DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);

    break;

  default:
    break;
  }

  // 在合适的地方添加pitch重力补偿前馈力矩
  // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
  // ...

  // 设置反馈数据,主要是imu和yaw的ecd
  gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
  gimbal_feedback_data.yaw_motor_single_round_angle =
      big_yaw_motor->measure.angle_single_round;

  // 推送消息
  PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
