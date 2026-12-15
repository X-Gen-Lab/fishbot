# 迁移基线与行为对照

原生 ESP-IDF 工程的迁移基线为
[xplat-fishbot `b6416b1`](https://github.com/X-Gen-Lab/xplat-fishbot/tree/b6416b1a1cb537f61f55559f75ddf5575ded9590)。
本次从上游 main 的
[`71c2148`](https://github.com/X-Gen-Lab/xplat-fishbot/tree/71c2148ec2cdcb059846a2f64bdff229a43ab7e3)
核对麦轮几何、速度规划和 PWM。原设计稿保留为历史输入，接口以现行源码为准。

| 旧输入或能力 | 当前责任与验证 |
|---|---|
| boards/fishbot_4wd_v2、board_pins、profile_probe | config、board、生成头、板图。接线互换负例与目标编译检查 |
| project.json、component.json、prepare、layout、build_test、receipt | 原生组件、编译数据库、目标闭包、清单摘要、依赖锁和工件负例。移除自定义平台导出、平台缓存协议和专属回执 |
| product、profile、profile_test | 三份配置及 Schema。校验数值、控制窗口、签收、轮位和未知值。模拟参数只进 SIL |
| ports/esp_idf/drive、driver_test | board/drive、逐点申请与释放、通道故障、模计数和全关断的 SDK Mock |
| sensing、sensors.c、tests/sensors | sensing 纯解析与 ADC、RMT、IMU，board 持有 I²C，chassis 编排，分别注入总线、队列、传感器和任务错误 |
| motion、control、tests/motion、tests/control、low_speed | 同名生产组件，保留 PI、低速、协方差、18 万周期及断联测试。新旧规划参数分别验证 |
| src/app、tests/app、microros 的本地合同 | chassis 保留 24 排列、撤销、会话、邮箱、截止、启动和快照。未移植 micro-ROS 通信实体及协议 |
| panel、preview、frames | panel 消费只读值，回归像素与传输，通信页改诊断页 |
| simulation、sil_metrics、replay | tests/sil 使用生产控制与独立动力学、固定种子、双跑和故障判据 |
| tests/acceptance | 保留 T07/T08 离线计算与失败向量，空 CSV 不是实测资料 |
| ros2、integrations、agent、mobile、网络、烧写与 brownout | 范围排除。未移植远程授权、桥接、导航、烧写或移动端控制。PC 采用独立的[本机串口协议](station.md) |

## 本版从上游 V4 采用的参数

- [基础配置](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/config/product.json#L3-L39)
  给出 X 型麦轮名义轮距 177 mm、轴距 216 mm 和每计数 76159 nm。
  推导及未签收项见[运动与估计](control.md)。
- 上游基础档平移及轮速上限为 0.18 m/s。独立 Mobile 固件在特定条件下
  [改用手动档](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/src/app/control_loop.c#L193-L221)。
  本版静态采用该档的[规划参数](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/src/app/profile.h#L18-L21)，
  平移和单轮速度上限 0.311 m/s，偏航 1.582697 rad/s，加减速 2.5 m/s²，
  Jerk 170 m/s³。设备仅使用 serial 模式。
- 上游[独立 Mobile 启动分支](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/src/app/app.c#L53-L57)
  使用 [1 kHz 载波](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/ports/esp_idf/drive.c#L195-L201)，
  其他固件使用 20 kHz。本版 MCPWM 固定为 1 kHz，每周期 500 格。

上游[两次悬空正向试验](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/docs/verification.md#L3-L14)
用名义刻度换算满输出轮速，最慢轮向下取整得到 0.311 m/s。
试验未覆盖反向、横移或地面负载。上游的手动 PID、前馈、可调占空比、
500 ms 指令寿命和电源授权条件均未移植。本版将 PI 占空比幅值上限从
0.15 改为 1.0，保留增益 0.6/1.5 和控制器命令寿命上限 250 ms。
串口命令自设备采样端点起 200 ms 过期。旧限幅另在相同 X 型几何下回归。

本仓[历史配置 `d92be07`](https://github.com/X-Gen-Lab/fishbot/tree/d92be0750ae9d28c51961f04682418bf3c8be953/fishbot-chassis/config)
只作主机回归对照，见[双档复验](control.md)。逐次写入复核撤销和寿命、
旧会话隔离、ADC 缺失时降级及调度隔离按本版合同验证。
M2 未起转和超声异常的历史观测见[板卡未决项](hardware.md)。
