#ifndef SHOOT_H
#define SHOOT_H
#include <stdint.h>

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();
uint8_t ShootFeedbackReady(void);

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

#endif // SHOOT_H
