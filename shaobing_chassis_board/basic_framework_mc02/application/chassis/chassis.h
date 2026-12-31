#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>



/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 * 
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 * 
 */
void ChassisTask();

/* Called by the motor task before computing any PID outputs. */
uint8_t ChassisMotorControlReady(uint8_t motors_ready);

 void chassis_power_control(float*final_I_out);
#endif // CHASSIS_H
