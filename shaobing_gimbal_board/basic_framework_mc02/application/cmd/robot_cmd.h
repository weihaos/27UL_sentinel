#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H
#include <stdint.h>


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 2 ms 周期更新本地指令，电机目标提交后再发板间命令
 * 
 */
void RobotCMDTask();
void RobotCMDCommit(uint8_t gimbal_ok);
void RobotCMDSend(void);

#endif // !ROBOT_CMD_H
