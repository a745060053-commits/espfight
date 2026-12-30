# espfight

Orin 从底盘 CAN 接收 MARK1 遥控数据，通过 USB 串口转发给 ESP32-S3。ESP32-S3 使用 CircuitPython，通过 CAN 控制俯仰电机，通过 GPIO6 输出舵机 PWM。

**v1.1.0 调整了舵机上电行为。** ESP32 开始运行 `code.py` 后，GPIO6 保持低电平。即使遥控器已连接、俯仰电机已完成回位，程序也会等到手动模式下检测到 SW7 档位变化，才输出第一组舵机控制脉冲。

**v1.1.1 为中文注释版。** 已安装 v1.1.0 的设备无需为此更新。审查时可以沿下面三条路径阅读。

- [ESP32 控制端](CIRCUITPY/code.py) 的 `on_rc` 判断 SW7 是否变化，`tick_servo` 处理复位和超时，`disable_servo` 关闭输出并清除计时。
- [俯仰控制](CIRCUITPY/code.py) 从 `probe` 检查总线和电机开始，经过 `begin_enable` 和 `start_home`，随后由 `on_feedback` 校验实测状态、`tick` 更新控制目标。
- [Orin 桥接端](Orin/mark1_rc_bridge_fixed.py) 的 `latest_frame` 筛选遥控帧，`Board.forward` 负责转发，`Board.receive` 校验应答。[离线测试](tests/test_servo.py) 从 ESP32 收到串口消息开始模拟。

## 版本对照

| 版本 | ESP32 启动时的舵机输出 | 源码位置 |
| --- | --- | --- |
| [v1.0.0 原始实机存档](https://github.com/a745060053-commits/espfight/tree/v1.0.0) | 主循环开始前发送 500 μs 复位脉冲 | 两份脚本均在仓库根目录 |
| [v1.1.0 等待 SW7](https://github.com/a745060053-commits/espfight/tree/v1.1.0) | 默认无脉冲，首次有效拨动后恢复原有动作 | [CIRCUITPY/code.py](CIRCUITPY/code.py) 和 [Orin/mark1_rc_bridge_fixed.py](Orin/mark1_rc_bridge_fixed.py) |
| [v1.1.1 中文注释版](https://github.com/a745060053-commits/espfight/tree/v1.1.1) | 与 v1.1.0 相同 | [查看注释和文档差异](https://github.com/a745060053-commits/espfight/compare/v1.1.0...v1.1.1) |

[只看舵机逻辑改动](https://github.com/a745060053-commits/espfight/commit/1a4828b43e0cec22b8de54cb24fada40f6478d67) · [比较两个版本](https://github.com/a745060053-commits/espfight/compare/v1.0.0...v1.1.0) · [更新记录](CHANGELOG.md)

从 v1.0.0 升级到 v1.1.0 只需更新 ESP32 端的 `code.py`。Orin 脚本在 v1.1.0 仅移动了仓库路径。如果已有脚本直接从仓库根目录取文件，请同步更新路径。仓库不包含 CircuitPython 固件、Orin 系统服务或完整运行环境。

## 舵机什么时候会动

| 事件 | v1.1.0 的行为 |
| --- | --- |
| 首次收到遥控帧，或遥控间隔超过 120 ms 后收到第一帧 | 记录当前 SW7 档位，不触发动作 |
| 俯仰电机回位，或刚进入手动模式 | 继续等待 SW7 变化 |
| 手动模式下 SW7 改变档位 | 两个方向均可触发。默认输出 2500 μs，约 100 ms 后切换到 500 μs 并持续保持。期间再次变化会重新计时 |
| 遥控间隔超过 120 ms、执行停机或收到 `servo_off` | 停止输出脉冲，取消尚未执行的复位，重新等待 SW7 变化 |
| 尚未解锁时收到 `servo_pwm` 或 `servo_angle` | 拒绝命令，返回 `ok: false` 和 `reason: waiting_for_sw7` |

这里的 120 ms 是舵机停止输出的阈值。俯仰电机在手动模式下仍使用原来的 2 秒遥控超时。关闭 PWM 不会切断舵机电源，也不保证机构保持位置。

## 验证范围

当前版本已做离线模拟，尚未在实机上验证长时间断电后的行为。程序没有舵机位置反馈，不能判断实际转角、圈数或复位是否完成。

- **整机上电**时，程序只能控制 `code.py` 接管 GPIO6 后的输出，无法约束固件启动阶段或舵机内部的自检动作。
- **仅舵机断电**时，仍在运行的 ESP32 可能继续输出此前的保持脉冲，舵机恢复供电时可能动作。
- 实机验证前请断电并解除机械负载。可先断开舵机，用逻辑分析仪检查 GPIO6 在上电、遥控连接和进入手动模式期间有无脉冲。不要带载调试。

在仓库根目录使用 Python 3 运行离线测试，测试使用标准库模拟硬件，不连接设备。

```sh
python -B -m unittest discover -s tests -v
```

## 取回指定版本

以下命令分别导出各版本的 ZIP 文件，不切换当前工作目录。原版会在启动时主动发送复位脉冲。

```sh
git archive -o espfight-v1.0.0.zip v1.0.0
git archive -o espfight-v1.1.0.zip v1.1.0
git archive -o espfight-v1.1.1.zip v1.1.1
```
