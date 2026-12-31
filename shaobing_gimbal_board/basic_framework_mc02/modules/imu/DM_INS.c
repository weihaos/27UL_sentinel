#include "DM_INS.h"
#include "string.h"
#include "bsp_log.h"

/* ===================== 内部函数 ===================== */

static void DMIMUDecode(CANInstance *can);
static void DMIMULostCallback(void *imu_ptr);

static float uint_to_float(int x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    return ((float)x) * span / ((float)((1 << bits) - 1)) + x_min;
}

/* ===================== CAN Decode ===================== */

static void DMIMUDecode(CANInstance *can)
{
    uint8_t *p = can->rx_buff;
    DMIMUInstance *imu = (DMIMUInstance *)can->id;

    DaemonReload(imu->daemon);

    switch (p[0])
    {
        case ACCEL_DATA:
            imu->measure.accel[0] = uint_to_float(p[3]<<8 | p[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
            imu->measure.accel[1] = uint_to_float(p[5]<<8 | p[4], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
            imu->measure.accel[2] = uint_to_float(p[7]<<8 | p[6], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
            break;

        case GYRO_DATA:
            imu->measure.gyro[0] = uint_to_float(p[3]<<8 | p[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
            imu->measure.gyro[1] = uint_to_float(p[5]<<8 | p[4], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
            imu->measure.gyro[2] = uint_to_float(p[7]<<8 | p[6], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
            break;

        case EULER_DATA:
            imu->measure.pitch = uint_to_float(p[3]<<8 | p[2], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
            imu->measure.yaw   = uint_to_float(p[5]<<8 | p[4], YAW_CAN_MIN,   YAW_CAN_MAX,   16);
            imu->measure.roll  = uint_to_float(p[7]<<8 | p[6], ROLL_CAN_MIN,  ROLL_CAN_MAX,  16);
            break;

        case QUAT_DATA:
        {
            int w = p[1]<<6 | ((p[2]&0xF8)>>2);
            int x = (p[2]&0x03)<<12 | (p[3]<<4) | ((p[4]&0xF0)>>4);
            int y = (p[4]&0x0F)<<10 | (p[5]<<2) | ((p[6]&0xC0)>>6);
            int z = (p[6]&0x3F)<<8 | p[7];

            imu->measure.quat[0] = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
            imu->measure.quat[1] = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
            imu->measure.quat[2] = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
            imu->measure.quat[3] = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
        }
        break;
    }
}

/* ===================== Daemon ===================== */

static void DMIMULostCallback(void *imu_ptr)
{
    DMIMUInstance *imu = (DMIMUInstance *)imu_ptr;
    // LOG_WARN("DM IMU LOST");
    imu->enable_flag = 0;
}

/* ===================== Init ===================== */

DMIMUInstance *DMIMUInit(DMIMU_Init_Config_s *config)
{
    DMIMUInstance *imu = malloc(sizeof(DMIMUInstance));
    memset(imu, 0, sizeof(DMIMUInstance));

    config->can_init_config.can_module_callback = DMIMUDecode;
    config->can_init_config.id = imu;
    imu->can_instance = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s daemon_conf =
    {
        .callback = DMIMULostCallback,
        .owner_id = imu,
        .reload_count = 10,
    };
    imu->daemon = DaemonRegister(&daemon_conf);

    imu->enable_flag = 1;
    return imu;
}

/* ===================== 请求 / 控制 ===================== */

static void imu_send_cmd(DMIMUInstance *imu, uint8_t reg, uint8_t ac, uint32_t data)  //发送命令
{
    uint8_t *tx = imu->can_instance->tx_buff;

    tx[0] = 0xCC;
    tx[1] = reg;
    tx[2] = ac;
    tx[3] = 0xDD;
    memcpy(&tx[4], &data, 4);

    CANTransmit(imu->can_instance, 1);
}

void DMIMURequestAccel(DMIMUInstance *imu) //	请求加速度计
{
    imu_send_cmd(imu, ACCEL_DATA, CMD_READ, 0);
}

void DMIMURequestGyro(DMIMUInstance *imu)    //	请求陀螺仪
{
    imu_send_cmd(imu, GYRO_DATA, CMD_READ, 0);
}

void DMIMURequestEuler(DMIMUInstance *imu) //	请求欧拉角
{
    imu_send_cmd(imu, EULER_DATA, CMD_READ, 0);
}

void DMIMURequestQuat(DMIMUInstance *imu) //	请求四元数
{
    imu_send_cmd(imu, QUAT_DATA, CMD_READ, 0);
}

void DMIMUReboot(DMIMUInstance *imu)  //	重启IMU
{
    imu_send_cmd(imu, REBOOT_IMU, CMD_WRITE, 0);
}

void DMIMUAccelCali(DMIMUInstance *imu)   //	加速度计标定
{
    imu_send_cmd(imu, ACCEL_CALI, CMD_WRITE, 0);
}

void DMIMUGyroCali(DMIMUInstance *imu)    //	陀螺仪标定
{
    imu_send_cmd(imu, GYRO_CALI, CMD_WRITE, 0);
}
void DMIMUSetActiveMode(DMIMUInstance *imu)     //	设置主动模式
{
    imu_send_cmd(imu, CHANGE_ACTIVE, CMD_WRITE, 1);
}

void DMIMUSetRequestMode(DMIMUInstance *imu)   //	设置请求模式
{
    imu_send_cmd(imu, CHANGE_ACTIVE, CMD_WRITE, 0);
}
void DMIMUSetActivePeriod(DMIMUInstance *imu, uint32_t period_ms)   //	设置主动模式下的周期
{
    imu_send_cmd(imu, SET_DELAY, CMD_WRITE, period_ms);
}
void DMIMUSetOutputMask(DMIMUInstance *imu, uint32_t mask)   //	设置输出掩码
{
    imu_send_cmd(imu, DATA_OUTPUT_SELECTION, CMD_WRITE, mask);
}
void DMIMUEnableAccelGyroEuler(DMIMUInstance *imu)   //	使能加速度计,陀螺仪和欧拉角输出
{
    uint32_t mask =
        (1 << ACCEL_DATA) |
        (1 << GYRO_DATA)  |
        (1 << EULER_DATA);

    imu_send_cmd(imu, DATA_OUTPUT_SELECTION, CMD_WRITE, mask);
}

void DMIMUEnableAll(DMIMUInstance *imu)  //使能所有输出
{
    uint32_t mask =
        (1 << ACCEL_DATA) |
        (1 << GYRO_DATA)  |
        (1 << EULER_DATA) |
        (1 << QUAT_DATA);

    imu_send_cmd(imu, DATA_OUTPUT_SELECTION, CMD_WRITE, mask);
}

void DMIMUDisableAllOutput(DMIMUInstance *imu) 	//失能所有输出
{
    imu_send_cmd(imu, DATA_OUTPUT_SELECTION, CMD_WRITE, 0);
}
