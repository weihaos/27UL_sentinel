#ifndef __DM_IMU_H
#define __DM_IMU_H

#include "can_comm.h"
#include "daemon.h"
#include "cmsis_os.h"

/* ===================== 官方量程宏（原样保留） ===================== */

#define ACCEL_CAN_MAX      (235.2f)
#define ACCEL_CAN_MIN      (-235.2f)
#define GYRO_CAN_MAX       (34.88f)
#define GYRO_CAN_MIN       (-34.88f)
#define PITCH_CAN_MAX      (90.0f)
#define PITCH_CAN_MIN      (-90.0f)
#define ROLL_CAN_MAX       (180.0f)
#define ROLL_CAN_MIN       (-180.0f)
#define YAW_CAN_MAX        (180.0f)
#define YAW_CAN_MIN        (-180.0f)
#define TEMP_MIN           (0.0f)
#define TEMP_MAX           (60.0f)
#define Quaternion_MIN     (-1.0f)
#define Quaternion_MAX     (1.0f)

/* ===================== 官方命令 ===================== */

#define CMD_READ   0
#define CMD_WRITE  1

typedef enum
{
    COM_USB = 0,
    COM_RS485,
    COM_CAN,
    COM_VOFA
} imu_com_port_e;

typedef enum
{
    CAN_BAUD_1M = 0,
    CAN_BAUD_500K,
    CAN_BAUD_400K,
    CAN_BAUD_250K,
    CAN_BAUD_200K,
    CAN_BAUD_100K,
    CAN_BAUD_50K,
    CAN_BAUD_25K
} imu_baudrate_e;

typedef enum
{
    REBOOT_IMU = 0,
    ACCEL_DATA,
    GYRO_DATA,
    EULER_DATA,
    QUAT_DATA,
    SET_ZERO,
    ACCEL_CALI,
    GYRO_CALI,
    MAG_CALI,
    CHANGE_COM,
    SET_DELAY,
    CHANGE_ACTIVE,
    SET_BAUD,
    SET_CAN_ID,
    SET_MST_ID,
    DATA_OUTPUT_SELECTION,
    SAVE_PARAM = 254,
    RESTORE_SETTING = 255
} reg_id_e;

/* ===================== 测量数据（对标 DM_Motor_Measure_s） ===================== */

typedef struct
{
    float accel[3];
    float gyro[3];

    float pitch;
    float roll;
    float yaw;

    float quat[4];
    float temperature;
} DM_IMU_Measure_s;

/* ===================== Instance（核心） ===================== */

typedef struct
{
    DM_IMU_Measure_s measure;

    CANInstance     *can_instance;
    DaemonInstance  *daemon;

    uint8_t enable_flag;

} DMIMUInstance;

/* ===================== Init 配置 ===================== */

typedef struct
{
    CAN_Init_Config_s can_init_config;
} DMIMU_Init_Config_s;

/* ===================== API ===================== */

DMIMUInstance *DMIMUInit(DMIMU_Init_Config_s *config);

/* 请求类接口（请求模式用） */
void DMIMURequestAccel(DMIMUInstance *imu);
void DMIMURequestGyro(DMIMUInstance *imu);
void DMIMURequestEuler(DMIMUInstance *imu);
void DMIMURequestQuat(DMIMUInstance *imu);

/* 控制类接口 */
void DMIMUReboot(DMIMUInstance *imu);
void DMIMUAccelCali(DMIMUInstance *imu);
void DMIMUGyroCali(DMIMUInstance *imu);

void DMIMUSetActiveMode(DMIMUInstance *imu);
void DMIMUSetRequestMode(DMIMUInstance *imu);
void DMIMUSetActivePeriod(DMIMUInstance *imu, uint32_t period);
void DMIMUSetOutputMask(DMIMUInstance *imu, uint32_t mask);
void DMIMUEnableAccelGyroEuler(DMIMUInstance *imu);
void DMIMUEnableAll(DMIMUInstance *imu);
void DMIMUDisableAllOutput(DMIMUInstance *imu); 
#endif
