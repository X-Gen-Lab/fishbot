# FishBot

本仓库只维护 [FishBot Chassis V1.1](fishbot-chassis/README.md)，面向 FishBot 四驱 V2 和 ESP32-S3。原生 ESP-IDF v6.1.1 工程、只读串口采集与分析、Host 验证和独立动力学模型都在该目录。

**仅限 Observe。** 轮位、方向、执行器和停止条件没有实物签收。禁止实物运动。本仓库不提供在线授权、串口 PWM、远程配置或固件发布。

- [从干净检出开始构建](fishbot-chassis/docs/build.md)
- [串口采集与回放](fishbot-chassis/docs/capture.md) · [波形分析](fishbot-chassis/docs/analysis.md)
- [标定流程](fishbot-chassis/tests/acceptance/calibration/) · [硬件验收](fishbot-chassis/docs/hardware_acceptance.md)
- [接口与任务](fishbot-chassis/docs/architecture.md)
- [安全不变量](fishbot-chassis/docs/safety.md)
- [验证和交付边界](fishbot-chassis/docs/verification.md)
- [来源与迁移决策](fishbot-chassis/docs/migration.md)

产品材料限内部开发验证。适用归属和许可见 [NOTICE](NOTICE) 和 [LICENSE](LICENSE)。
