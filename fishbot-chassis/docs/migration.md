# 迁移基线与行为对照

以 [X-Gen-Lab/xplat-fishbot 的指定提交](https://github.com/X-Gen-Lab/xplat-fishbot/tree/b6416b1a1cb537f61f55559f75ddf5575ded9590) 导出的只读文件为基线。开工时远端 HEAD 为 71c2148ec2cdcb059846a2f64bdff229a43ab7e3。本机参考工作树停在 85c8674，未切换分支。原有设计稿 esp-idf-v6.1.1-architecture.md 保留作为历史输入，接口以现行源码为准。

| 旧输入或能力 | 当前责任与验证 |
|---|---|
| boards/fishbot_4wd_v2、board_pins、profile_probe | config、board、生成头、板图。接线互换负例与目标编译检查 |
| project.json、component.json、prepare、layout、build_test、receipt | 原生组件、编译数据库、目标闭包、清单摘要、依赖锁和工件负例。移除自定义平台导出、平台缓存协议和专属回执 |
| product、profile、profile_test | 三份配置及 Schema。校验数值、控制窗口、签收、轮位和未知值。模拟参数只进 SIL |
| ports/esp_idf/drive、driver_test | board/drive、逐点申请与释放、通道故障、模计数和全关断的 SDK Mock |
| sensing、sensors.c、tests/sensors | sensing 纯解析与 ADC、RMT、IMU，board 持有 I²C，chassis 编排，分别注入总线、队列、传感器和任务错误 |
| motion、control、tests/motion、tests/control、low_speed | 同名生产组件，保留规划数值、PI、低速、协方差、18 万周期及断联测试 |
| src/app、tests/app、microros 的本地合同 | chassis 保留 24 排列、撤销、会话、邮箱、截止、启动和快照。通信实体及协议不属于本次产品 |
| panel、preview、frames | panel 消费只读值，回归像素与传输，通信页改诊断页 |
| simulation、sil_metrics、replay | tests/sil 使用生产控制与独立动力学、固定种子、双跑和故障判据 |
| tests/acceptance | 保留 T07/T08 离线计算与失败向量，空 CSV 不是实测资料 |
| ros2、integrations、agent、mobile、网络、烧写与 brownout | 范围排除。不构建远程授权、桥接、导航、实板写入或移动控制，不以本地 Mock 代替这些测试 |

## 版本差异

后续 V4 增加移动操纵、配对、Wi-Fi、手动模式、500 ms 指令、单轮调参、假定麦轮几何和不同启动力矩。这些改变与差速 Observe、250 ms 寿命或未签收条件冲突，未整包合入。逐次写入复核撤销和寿命、旧会话隔离、ADC 缺失时降级、时钟调度隔离仍有本地意义。按本版合同分别在 control、chassis 和 sensing 验证。后续 ADC 路径只作校准流程参考，不沿用未验证电池阈值。

板图和历史方向只用于复核接线。M2 曾有输入端边沿却未起转，不能据此判定原因。约 30 cm 挡板最近 12 次历史读数均为 75 mm，保留异常且不套倍率。实板未获授权。
