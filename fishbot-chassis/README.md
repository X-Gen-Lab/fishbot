# FishBot Chassis V1.1

四驱 V2 底盘控制软件，采用 [X 型麦轮名义几何](docs/control.md)。
控制域每 10 ms 采集四路正交计数，执行时间、反馈、授权检查与关断事务。
服务域独占共享 I²C，采集六轴、声呐及电池电压，刷新状态 LED 和 SSD1306。
诊断任务在原有文本旁输出结构化记录。PC 端可离线回放原始字节、查看波形、
定位首故障和关断重试，并将测量与外部标定证据分开审核。

本版采用本机串口控制（`serial`），按[上游调试记录](docs/migration.md)
配置速度规划和 1 kHz MCPWM。上电和连接时保持静止，按住方向键才请求速度。
操控会话与个体标定分开，`commissioned=false` 表示标定未签收。
M2 曾未起转，后续悬空复验未复现，原因仍不明。声呐异常和 GPIO3、46
复位期间的电平仍须实物确认。

## 打开 PC 工作台

在本目录使用 Python 3.12 运行以下命令。

~~~bash
python -m pip install -r requirements.txt
python -B -m tools.station
~~~

浏览器打开 [本机工作台](http://127.0.0.1:8765/)，选择设备端口
（例如 `COM5`）并连接。可查看四轮反馈、录制和回放波形。
有动力试验前按[验收矩阵](docs/hardware_acceptance.md)复核 H01、H02、H03a。
按键、停止行为和协议见[工作台说明](docs/station.md)。
切换到下方只读工具前先断开工作台的串口。

### P2 运动与定位

方向盘支持前后、左右、四个斜向及原地左右旋转。悬空时可用
[十方向复核](docs/motion_matrix.md)检查各路编码器的方向、均速和停顿。
完成[六面和静置采集](docs/imu_capture.md)后，在惯性测量区载入候选，
即可对照轮式和 PC 融合的累计航向。可用[生产算法回放](docs/fusion_replay.md)
复算同一段记录。落地精度另按[外部参考流程](docs/odometry.md)核对。

## 从串口取得第一份报告

从本目录运行，使用 Python 3.12。将示例端口换成实际端口，输出目录必须是仓外新目录。

~~~bash
python -m pip install -r requirements.txt
python -B -m tools.telemetry ports
python -B -m tools.telemetry capture --port COM5 --seconds 61 --out ../../run-a
python -B -m tools.telemetry replay ../../run-a --chunk-size 1 --out ../../replay-a
python -B tests/acceptance/calibration/calibrate.py inspect ../../run-a
~~~

打开采集目录的 `report.html` 查看波形，先检查 `quality.json` 和
`manifest.json` 中的段、身份与缺口。回放从原始字节重新解析，不打开串口。
若需要核对已部署固件、读回摘要和复测结果，使用[实机记录复核](docs/session.md)。
仅有串口记录时，个体标定保持候选状态。

## 快速验证

从仓库根进入本目录。先按[构建指南](docs/build.md)安装固定 SDK、工具链及 Python 依赖。在已激活 ESP-IDF 环境中执行以下命令。

~~~bash
idf.py set-target esp32s3
idf.py build
python tools/qualify.py --build build --inspect
~~~

另开 Host 环境即可验证生产源码，无需设备和 SDK。完整工作台回归需要
Node.js 18 或更新版本，无需安装 npm 包。

~~~bash
python3 -m pip install -r requirements.txt
python3 tools/check.py
cmake -S tests/host -B build-host -G Ninja
cmake --build build-host
ctest --test-dir build-host --output-on-failure --no-tests=error
~~~

## 按问题查阅

| 想了解的内容 | 入口 |
|---|---|
| 启动、双核任务和对外值接口 | [架构](docs/architecture.md) · [chassis.h](components/chassis/include/fishbot/chassis.h) · [snapshot.h](components/common/include/fishbot/snapshot.h) |
| 引脚、总线、测量可信度 | [板卡](docs/hardware.md) · [配置](docs/configuration.md) |
| 两种运动学、轨迹、PI、协方差和低速边界 | [控制](docs/control.md) |
| 许可、停止、截止与首故障 | [安全](docs/safety.md) |
| OLED 像素、页面和发送调度 | [面板](docs/panel.md) |
| 复验、故障注入及工件归档 | [验证](docs/verification.md) · [构建](docs/build.md) |
| 采集与分析 | [协议与向量](docs/telemetry.md) · [采集及回放](docs/capture.md) · [指标与图表](docs/analysis.md) |
| 设备标定和实物证据 | [标定工具](tests/acceptance/calibration/) · [硬件验收矩阵](docs/hardware_acceptance.md) |
| V1.1 初始范围与复验安排 | [历史执行方案](docs/v1_1_plan.md) |
| 参考修订和范围变化 | [迁移](docs/migration.md) |

发布资格按同一提交的独立证据审查，不能由 README、构建通过或单条 CI 结果代替。
