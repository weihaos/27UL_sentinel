# Sentinel 双板开发

用 CLion 打开本目录的 [CMakeLists.txt](CMakeLists.txt)，选择作为项目打开。首次加载时使用 Ninja 和 Debug。也可以像步兵工程一样，单独打开 [云台上板](shaobing_gimbal_board/basic_framework_mc02/CMakeLists.txt) 或 [底盘下板](shaobing_chassis_board/basic_framework_mc02/CMakeLists.txt)。每个入口都有自己的 CMake 工具链配置和可共享的 `.run` 文件。

## 烧录和断点调试

1. 确认 CLion 已启用嵌入式开发支持。在 Settings → Build, Execution, Deployment → Embedded Development 检查 OpenOCD 可执行文件。当前电脑的现有配置即可使用。
2. 先隔离执行机构动力，确认 DAPLink 的 SWD 接到要操作的板。两个 MCU 型号相同，烧录器不能根据固件名确定板型。只使用一只探针时，每次仅接目标板。
3. 在右上角选择下表中带 DAPLink 的配置。Run 会先构建对应目标，再下载、复位并运行。Debug 会下载并启动 GDB 调试。两项都设置为每次下载，避免换板后跳过写入。需要在启动时停下可先在该板 `Core/Src/main.c` 的 `main` 函数设断点。
4. 单纯检查编译时使用 Build。默认构建不会启动 OpenOCD。单独打开某块板时只需选它自己的配置。

| CLion 配置 | CMake 目标 | 根工程 Debug 输出 | GDB / Telnet / Tcl |
| --- | --- | --- | --- |
| DAPLink - Sentinel_gimbal | Sentinel_gimbal | `cmake-build-debug/gimbal/Sentinel_gimbal.elf` | 3333 / 4444 / 6666 |
| DAPLink - Sentinel_chassis | Sentinel_chassis | `cmake-build-debug/chassis/Sentinel_chassis.elf` | 3334 / 4445 / OpenOCD 默认值 |

独立工程输出在该板 `cmake-build-debug/` 目录。每个 ELF 同目录生成同名 BIN、HEX、MAP。旧 Makefile 的 `build/Basic_Framework_MC02.elf` 与这两套输出相互独立，不能混用。

两板都用各自根目录的 `daplink.cfg`，采用 CMSIS-DAP、SWD、4 MHz、STM32H7 和不依赖 nRESET 线的复位方式。原有 ST-Link 的 `openocd.cfg` 保留。云台配置可通过环境变量 `SENTINEL_GIMBAL_DAP_SERIAL` 选择探针。当前底盘配置未指定探针序列号或独立 Tcl 端口，建议每次只接一只探针并核对板型。

## 从命令行构建

工具为 CMake 3.22 或更新版、Ninja 和 GNU Arm Embedded 工具链。让 `arm-none-eabi-gcc`、`arm-none-eabi-size` 和 `arm-none-eabi-objcopy` 在 PATH 中可用，或用 `GCC_PATH` 指向工具链的 bin 目录。下面的命令需要 CMake 和 Ninja 在 PATH 中，使用 CLion 自带工具时也可从 IDE 直接构建。

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 6
```

两个独立工程也支持同一组命令。还提供 Release、RelWithDebInfo 和 MinSizeRel 预设。Debug 沿用原 Makefile 的 `-Og`、硬浮点 ABI、STM32H723 启动文件和链接脚本。

找到 OpenOCD 时，CMake 另提供 `flash_gimbal` 和 `flash_chassis` 两个可选目标。显式构建这两个目标会执行下载、校验、复位。CLion 的 DAPLink 配置直接使用对应 ELF，不需要再把 flash 目标设为启动前任务。

## 维护

- 固件使用原来的 C、汇编和链接文件。每板 `cmake/firmware.cmake` 单独列出所需文件和头文件目录。添加源文件时同步维护本板 Makefile 及该清单，避免引入测试模拟实现或其他芯片的启动文件。
- 根工程共用上板目录下的 Arm 工具链文件。单板独立打开时使用该板自己的工具链文件。
- 两块板均为 STM32H723VGT6，程序起始地址为 `0x08000000`。不要套用步兵 F407 的板级脚本或 Flash 大小。
- 主机回归可在本目录使用 MinGW GCC 执行 `& ./shaobing_gimbal_board/basic_framework_mc02/tests/run.ps1 -Compiler gcc`。
