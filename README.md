# 27UL_sentinel

基于 STM32H723 和 FreeRTOS 的哨兵双板电控工程。两块板分别构建，各自包含应用、驱动、启动文件和测试。直接克隆即可取得两套源码，无需初始化子模块。

| 工程 | 功能 | 入口 |
| --- | --- | --- |
| [云台上板](shaobing_gimbal_board/basic_framework_mc02) | 双 Yaw 分配、Pitch 重力补偿、遥控与视觉切换 | [应用层](shaobing_gimbal_board/basic_framework_mc02/application) |
| [底盘下板](shaobing_chassis_board/basic_framework_mc02) | 舵轮控制、功率控制、板间 CAN 通信 | [应用层](shaobing_chassis_board/basic_framework_mc02/application) |

## 构建

工具链为 Arm GNU Toolchain 13.3.1 和 GNU Make。确保 `arm-none-eabi-gcc` 和 `mingw32-make` 在 PATH 中。在仓库根目录使用 PowerShell 执行以下命令。

```powershell
mingw32-make -C shaobing_gimbal_board/basic_framework_mc02 -j4 all
mingw32-make -C shaobing_chassis_board/basic_framework_mc02 -j4 all
```

两块板的产物分别在各自的 `build/` 目录。两边默认文件名都是 `Basic_Framework_MC02`，使用时请核对板型。

## 主机回归

安装适用于主机的 MinGW GCC 后，在仓库根目录执行测试。测试使用模拟外设，无需连接控制板。

```powershell
& ./shaobing_gimbal_board/basic_framework_mc02/tests/run.ps1 -Compiler gcc
```

测试覆盖双轴规划、手动与视觉切换、超时和重获、PID 状态、电机输出及双板 CAN 通信。

## 联调前检查

[标定参数](shaobing_gimbal_board/basic_framework_mc02/application/gimbal/gimbal_calibration.h) 中的 Pitch 重力补偿取自模型初值。请先核实实际零位、安装方向、机械行程、配平和散热。上板两路 GM6020 使用电压控制，±25000 为 CAN 电压指令范围。视觉默认接收连续绝对航向角，模式 0 默认按无目标处理。

## 框架与许可

本工程基于 [湖大跃鹿电控框架的 MC02 移植版](https://gitee.com/hnuyuelurm/basic_framework_mc02)。保留了[云台工程许可](shaobing_gimbal_board/basic_framework_mc02/LICENSE)、[底盘工程许可](shaobing_chassis_board/basic_framework_mc02/LICENSE)和各组件随附的许可说明。
