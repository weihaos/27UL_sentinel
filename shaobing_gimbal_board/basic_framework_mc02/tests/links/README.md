# 上板串口离线回放

在云台板 `basic_framework_mc02` 目录用主机 GCC 运行。下面的 PowerShell 命令把测试程序放在临时目录。

```powershell
$exe = Join-Path $env:TEMP 'sentinel-gimbal-links-check.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -fshort-enums -Itests/links/mocks -Ibsp/usart -Imodules/master_machine -Imodules/remote tests/links/test_links.c bsp/usart/bsp_usart.c modules/master_machine/master_process.c modules/master_machine/seasky_protocol.c modules/remote/remote_control.c -o "$exe"
if ($LASTEXITCODE -eq 0) { & $exe }
```

测试链接固件中的串口回调、接收队列、DT7 解码器和视觉协议，并调用实际的 `CommandGuardStep`。模拟 HAL 毫秒时钟、收发状态和 DMA 缓冲区，覆盖半包、粘包、错误恢复、队列溢出、超时、计时回绕、非法数值及发送忙时的缓冲区保护。实机仍需核对遥控器通道、上位机帧格式、传输频率及物理掉线。

- 遥控器按 DT7 18 字节解码，串口 DMA 的接收长度为 36 字节。两拨杆均须有效，四个摇杆轴和拨轮均在 1024 ± 660 范围内。
- 上位机下行帧共 16 字节，依次为 `FF`、类型、模式、三个小端 float32 和 `0D`。视觉 `EC` 和导航 `ED` 各自计序号，分别根据接收时刻在满 100 ms 时失效。该格式没有校验和，无法检出所有载荷损坏。
- 上行保留 `78` 和 `88` 定界，俯仰在前、航向在后。115200 8N1 下姿态发送间隔至少 2 ms，VOFA 七通道发送间隔至少 4 ms。

## 视觉接管

`VisionGetControlSnapshot` 每拍调用一次。兼容接口 `VisionGetSnapshot` 仍可单独使用，其 `aim_valid` 对应 `target_valid`。两个接口共用接收队列，不能在同一拍轮流消费。

| 新鲜 EC 帧 | 链路在线 `aim_online` | 默认角度许可 `target_valid` | 帧内发射许可 `fire_permitted` |
|---|---|---|---|
| 0 · NO_FIRE | 是 | 否 | 否 |
| 1 · AUTO_FIRE | 是 | 是 | 是 |
| 2 · AUTO_AIM | 是 | 是 | 否 |

上表描述稳定收帧时的行为。旧结构中的 `target_state` 没有对应的线上字段。当前未核实发送端模式 0 的确切含义，默认按无目标处理。确认模式 0 仍提供可用角度后，可在整个工程添加 `-DVISION_NO_FIRE_HAS_TARGET=1`，离线回放也可在上述 GCC 命令中加入该选项。两种策略都接受合法的零角，且模式 0 均禁止发射。帧内许可仍须满足控制层的接管、拨轮和过渡条件。

同一模式内，已经在线的通道在取队列时出现超时或坏帧，又随即收到有效帧，先向控制层交付一次失效。下一拍即可使用仍在有效期内的恢复帧。默认策略下，同一批 EC 先丢目标后恢复也会撤销一次目标和发射许可，链路保持在线。

切入视觉时，EC 和 ED 分别屏蔽切入当拍及此前已解析的全部序号，含当拍暂缓交付的恢复帧。两路分别收到新帧后才能接管。遥控恢复后仍需按控制层要求重新确认停机。
