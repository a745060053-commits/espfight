# 更新记录

## v1.1.0 · 舵机等待 SW7 后才输出脉冲

- 移除 ESP32 启动时的 500 μs 复位指令。手动模式下首次检测到 SW7 变化后，仍按原有时序动作和复位。
- 遥控帧间隔超过 120 ms、停机或执行 `servo_off` 时关闭 PWM 并清除复位定时器，避免定时器再次开启输出。
- 串口兼容性变化：锁定期间 `servo_pwm` 和 `servo_angle` 返回 `waiting_for_sw7`。配置命令 `servo_cfg` 不会解锁输出。
- 将原根目录中的两个脚本分别移入 `CIRCUITPY/` 和 `Orin/`，补充离线测试。Orin 脚本内容、俯仰控制参数和遥控帧格式保持不变。
- 验证范围为模拟输入和 PWM 输出，尚未实机验证。

## v1.0.0 · 原始实机存档

对应原始提交 [9e490e6](https://github.com/a745060053-commits/espfight/commit/9e490e651b8e39f11d03c590c3b6a4e1e499d19a)。`code.py` 和 `mark1_rc_bridge_fixed.py` 均位于仓库根目录。ESP32 启动时即输出舵机复位脉冲。
