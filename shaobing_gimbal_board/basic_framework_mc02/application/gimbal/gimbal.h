#ifndef GIMBAL_H
#define GIMBAL_H
#include <stdint.h>




/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();
void GimbalSample(void);

/**
 * @brief 云台任务
 * 
 */
/* False means the current command was rejected, including a mid-cycle feedback loss. */
uint8_t GimbalTask(void);



#endif // GIMBAL_H
