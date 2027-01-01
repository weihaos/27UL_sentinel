#ifndef GIMBAL_H
#define GIMBAL_H
#include <stdint.h>




/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();
void GimbalSample(void);

enum {
    GIMBAL_FAULT_LK = 1u, GIMBAL_FAULT_SMALL = 2u, GIMBAL_FAULT_PITCH = 4u,
    GIMBAL_FAULT_IMU = 8u, GIMBAL_FAULT_NUMERIC = 16u,
    GIMBAL_FAULT_SMALL_RANGE = 32u, GIMBAL_FAULT_PITCH_RANGE = 64u
};
uint8_t GimbalFeedbackFaults(void);

/**
 * @brief 云台任务
 * 
 */
/* False means the current command was rejected, including a mid-cycle feedback loss. */
uint8_t GimbalTask(void);



#endif // GIMBAL_H
