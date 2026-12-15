# FishBot

本仓库只维护 [FishBot Chassis V1.1](fishbot-chassis/README.md)，面向 FishBot 四驱 V2 和 ESP32-S3。该目录包含 ESP-IDF v6.1.1 固件、本机串口工作台、只读采集与分析工具、Host 验证和独立动力学模型。

在 `fishbot-chassis` 目录运行 `python -B -m tools.station` 打开
[PC 工作台](fishbot-chassis/docs/station.md)。固件上电静止，按住方向键时
通过串口请求闭环速度，松开即请求停止。轮位、方向和物理停机仍待实测，
`commissioned=false` 表示标定未签收。有动力试验条件见[硬件验收](fishbot-chassis/docs/hardware_acceptance.md)。

- [从干净检出开始构建](fishbot-chassis/docs/build.md)
- [串口采集与回放](fishbot-chassis/docs/capture.md) · [波形分析](fishbot-chassis/docs/analysis.md)
- [标定流程](fishbot-chassis/tests/acceptance/calibration/) · [硬件验收](fishbot-chassis/docs/hardware_acceptance.md)
- [接口与任务](fishbot-chassis/docs/architecture.md)
- [安全不变量](fishbot-chassis/docs/safety.md)
- [验证和交付边界](fishbot-chassis/docs/verification.md)
- [来源与迁移决策](fishbot-chassis/docs/migration.md)

产品材料限内部开发验证。适用归属和许可见 [NOTICE](NOTICE) 和 [LICENSE](LICENSE)。
