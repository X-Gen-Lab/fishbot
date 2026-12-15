# 静态配置

| 输入 | 数据及约束 |
|---|---|
| [board.json](../config/board.json) | ESP32-S3、240 MHz、4 MiB、24 个独占 GPIO、显示与 IMU 地址、100 kHz 总线、PWM 时基及参考分压比 |
| [chassis.json](../config/chassis.json) | serial、X 型麦轮、10 ms 周期、速度与加速度限制、Jerk、PI、占空比及反馈上限 |
| [calibration.json](../config/calibration.json) | 轮距、轴距、米每计数、按插座记录的参考符号。轮位、半径、传动比、安装轴、零偏和实测修正保留 null。commissioned 固定为 false |
| [model.json](../tests/sil/model.json) | 只用于 SIL 的动力学和场景参数，由 Host 子目录单独生成 |

产品只加载一套静态配置。名义轮距 177 mm、轴距 216 mm，每计数 76159 nm。
平移和单轮速度上限均为 0.311 m/s，偏航上限 1.582697 rad/s。
加减速限值均为 2.5 m/s²，Jerk 限值 170 m/s³。
PI 保留 Kp = 0.6、Ki = 1.5。`max_duty` 是归一化输出幅值上限，
允许范围为 (0, 1]，当前取 1.0（100%）。运动许可与此限值独立。
1.5 m/s 是拒绝异常反馈的阈值。规划上限不能证明电机能达到相应速度。
详见[运动与估计](control.md)和[参数来源](migration.md)。

本机串口控制的起步补偿和轮速修正写入 `chassis.json` 的 `control` 并计入配置摘要。
这些参数属于产品控制策略，个体标定仍待实测签收。

| 参数 | 当前值 | 用途和取值范围 |
|---|---:|---|
| `serial_friction_duty` | 0.215 | 摩擦补偿幅值，范围 [0, 1] |
| `serial_speed_gain` | 1.1 s/m | 轮速前馈比例，范围 [0, 100) s/m |
| `serial_start_duty` | 0.38 | 起步爬升辅助的最大底值，范围 [摩擦补偿幅值, 1] |
| `serial_trim_duty` | 0.022 | 轮速误差等于目标速度时附加的比例输出幅值，范围 [0, 0.1] |
| `serial_trim_per_s` | 0.60 /s | 轮速误差等于目标速度时附加的积分速率，范围 [0, 2] 归一化幅值/秒 |
| `serial_dither_duty` | 0.08 | 低速时叠加的对称占空比微动幅值，范围 [0, 0.15]，设为 0 关闭微动 |

仅 `local_control` 使用上述六项，最终输出仍受 `max_duty` 限制。
两个轮速修正参数可分别设为 0，关闭对应的附加项，基础 PI 增益不变。
例如选择历史上限 0.15 时，即便配置的起步辅助幅值更大，最多也只能请求 15%。
原 PI 在悬空短时测试的低速档未取得计数，较高输出也只取得零星计数。
这组补偿值供实测调试，不能当作已测定的机械起转阈值或堵转证据。

[生成器](../tools/configure.py) 拒绝重复键、非有限值、类型错误、额外字段、引脚别名、未复核的接线、错误模式、无效反馈范围和超过 32 点的轨迹窗口。每份 JSON 均以 [Draft 7 Schema](../config/schemas) 验证。接线摘要用于阻止无意换线。更换板卡需连同原始依据、独立对照及故障测试一起审查。

CMake 配置时以当前 Python 执行生成器。输入、Schema、生成脚本与当前 Git 引用列入重新配置依赖。只有内容变化时才更新文件。输出位于构建目录 generated 下，包括 fishbot/board_config.h、profile.h、mapping_profile.h 和 profile.sha256。签收开关无运行时解析或宏覆盖。生成配置摘要按三份 JSON 排序、紧凑编码并计算 SHA-256，固件还记录完整 Git 提交。无 Git 的试验构建显示 unknown，禁止用于资格出包。

未签收时恒等置换仅保留 M1 至 M4 的插座顺序。四路通道掩码表示物理能力，不能授予运动许可。方向变换只在 Control 按配置执行。
[串口操控](station.md)仅申请短时速度，不能写入配置或改变签收状态。
非零输出受[设备端许可和截止](safety.md)约束。

[配置测试](../tests/host/config_test.py)独立复算编码器刻度、偏航上限和 PWM 时基，
拒绝旧轮距、旧刻度、重复四倍频和旧载波。测试还逐对交换 24 根信号、逐对制造重号，
检查 32 点数学边界、浮点非法值、错误签收和虚拟参数注入。
修改配置后再次运行 `idf.py build`，比较启动摘要与 `generated/profile.sha256`。
