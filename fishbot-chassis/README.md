# FishBot Chassis V1.0

四驱 V2 底盘控制软件，采用 [X 型麦轮名义几何](docs/control.md)。
控制域每 10 ms 采集四路正交计数，执行时间、反馈、授权检查与关断事务。
服务域独占共享 I²C，采集六轴、声呐及电池电压，刷新状态 LED 和 SSD1306。
诊断任务输出周期分布和首故障。

**实机固件固定 Observe，commissioned=false，禁止实物运动。**
本版按[上游调试记录](docs/migration.md)配置速度规划和 1 kHz MCPWM，
没有手动驾驶入口。只有 Host 和 SIL 可以使用合成签收。
M2 曾未起转，后续悬空复验未复现，原因仍不明。声呐异常和 GPIO3、46
复位期间的电平仍须实物确认。

## 快速验证

从仓库根进入本目录。先按[构建指南](docs/build.md)安装固定 SDK、工具链及 Python 依赖。在已激活 ESP-IDF 环境中执行以下命令。

~~~bash
idf.py set-target esp32s3
idf.py build
python tools/qualify.py --build build --inspect
~~~

另开 Host 环境即可验证生产源码，无需设备和 SDK。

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
| 参考修订和范围变化 | [迁移](docs/migration.md) |

发布资格按同一提交的独立证据审查，不能由 README、构建通过或单条 CI 结果代替。
