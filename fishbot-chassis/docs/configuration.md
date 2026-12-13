# 静态配置

| 输入 | 数据及约束 |
|---|---|
| [board.json](../config/board.json) | ESP32-S3、240 MHz、4 MiB、24 个独占 GPIO、显示与 IMU 地址、100 kHz 总线、PWM 时基及参考分压比 |
| [chassis.json](../config/chassis.json) | Observe、差速、10000 µs、线角速度、轮速、加减速、Jerk、PI 以及反馈上限 |
| [calibration.json](../config/calibration.json) | 轮距、轴距、米每计数、按插座记录的参考符号。轮位、半径、传动比、安装轴、零偏和实测修正保留 null。commissioned 固定为 false |
| [model.json](../tests/sil/model.json) | 只用于 SIL 的动力学和场景参数，由 Host 子目录单独生成 |

[生成器](../tools/configure.py) 拒绝重复键、非有限值、类型错误、额外字段、引脚别名、未复核的接线、错误模式、无效反馈范围和超过 32 点的轨迹窗口。每份 JSON 均以 [Draft 7 Schema](../config/schemas) 验证。接线摘要用于阻止无意换线。更换板卡需连同原始依据、独立对照及故障测试一起审查。

CMake 配置时以当前 Python 执行生成器。输入、Schema、生成脚本与当前 Git 引用列入重新配置依赖。只有内容变化时才更新文件。输出位于构建目录 generated 下，包括 fishbot/board_config.h、profile.h、mapping_profile.h 和 profile.sha256。签收开关无运行时解析或宏覆盖。生成配置摘要按三份 JSON 排序、紧凑编码并计算 SHA-256，固件还记录完整 Git 提交。无 Git 的试验构建显示 unknown，禁止用于资格出包。

未签收时恒等置换仅保留 M1 至 M4 的插座顺序。四路通道掩码表示物理能力，不能授予运动许可。方向变换只在 Control 按配置执行。设备执行边界的 observe.c 另行拒绝所有非零占空比。

测试会逐对交换 24 根信号，另逐对制造重号，并检查 32 点数学边界、浮点非法值、错误签收和虚拟参数注入。修改配置后再次运行 idf.py build，比较启动摘要与 generated/profile.sha256。
