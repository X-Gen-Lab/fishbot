# 验证合同

所有软件证据按 Git 提交归档。每次改动后重新执行[构建指南](build.md)的相关检查，最终资格在相同冻结提交上重跑全套。执行者、命令、环境、退出码、原始结果及 SHA-256 保存在仓外。标签和一次历史绿色结果不能证明当前提交通过。

| 门禁 | 代码和可复验判据 |
|---|---|
| G01、G02 范围与架构 | tools/check.py 检查组件、头文件、依赖及实时路径。tests/target/verify.py 复核实际 IDF 图、编译单元和链接成员。只有八个产品组件及 main |
| G03 SDK | tools/sdk.py 检查固定标签、提交、子模块、工具及干净状态。真实 idf.py 生成并链接 ESP32-S3 应用和引导程序 |
| G04 板级 | tests/mocks/drive 和 tests/mocks/sensing 分别编译真实适配代码，检查资源顺序、H 桥 API、计数、RMT 回调、I²C 识别、ADC 校准及错误传播。面板另验 35 帧和首帧 74 处写失败 |
| G05、G06 算法与安全 | [控制](control.md) 和 [15 项不变量](safety.md)。24 种映射、方向、低速、授权、命令寿命、首故障、时间等号和停止。分别核对直接写入限制和本机 RUN 的代次、截止 |
| G07 运行时 | tests/mocks/chassis 覆盖启动、任务、看门狗、定时器、快照、跨线程读写、时钟回退、积压和迟到回调。QEMU 核对无命令时持续静止 |
| G08 故障注入 | 任意申请及释放失败须按所有权处理。驱动变异测试故意删减关断、放开直接写入、接受失效许可、恢复旧占空比换算或跳过停表等待，要求判定器逐一拒绝。传感器检查无回波、噪声、饱和、错误标识、读取失败和回调保留 |
| G09 质量 | 两套 Host 编译器均无警告或 Sanitizer 报错。公共头 C99/C++17 独立双包含，领域 GCC 分析，格式与配置检查通过。[命名检查](../tools/naming.py) 按 C 语法树区分声明、回调、函数与静态对象，检查公开函数的 Doxygen 简述、头文件保护宏以及 9 个命名负例。注释内容和所有权仍需人工审查 |
| G10 行为 | [当前档和历史档](control.md)各跑 27 场景两次，核对逐字节重放、真值误差、702 错配和 9 种 CSV 篡改。另验 18 万周期耐久。不得把仿真速度当作芯片执行时间 |
| G11 重建 | 两个独立干净输出对照源码、工具、配置、BIN、ELF、引导及分区。分析 MAP 和编译数据库中的绝对路径差异。增量再构建不得使用旧身份 |
| G12 远端 | 查询当前 Git SHA 的 push 工作流，核对静态、两种 Host、目标和 Required Gate 的结论 |
| G13 资料 | 按 README 实跑命令，对照实际目录、未签收限制、[归属](../../NOTICE) 和 notices |
| G14 独立审查 | 审查架构、嵌入式、控制安全并由独立 QA 从冻结 Git 对象复建。记录缺陷、责任范围、修复提交及复验结论 |
| G15 软件资格 | 证据齐备，所有适用门禁通过，无未关闭的 P0、P1 或阻塞性 P2。评分仅辅助判断 |

## V1.1 采集链与独立复验

每个编译器均须执行原有测试，以及下列新增检查。CI 显式检查新增测试的名称，
同时核对 JUnit 是否存在未执行项。独立复建时再比对 CTest 计划和两套 JUnit。

| 验证层 | 证据和判据 |
|---|---|
| 生产编码与独立解码 | `telemetry.encoder` 和 `telemetry.vectors` 对照[定长协议](telemetry.md)的 8 帧和损坏向量 |
| 串口、归档和分析 | `telemetry.protocol`、`telemetry.capture`、`telemetry.analysis` 验证任意分块、只读、分段、缺口和时间窗 |
| 本机串口操控 | `command.decode` 检查帧、速度和时限，`chassis.serial` 核对接收与撤销，`station.host` 核对[工作台](station.md)会话 |
| 工作台方向与定位 | `station.direction` 与 `station.position` 检查十向映射、按键释放、候选匹配和时间对齐。完整回归需 Node.js 18+ |
| 运动复核 | `commissioning.motion_matrix` 检查[悬空轮反馈](motion_matrix.md)，`commissioning.odometry` 检查[独立参考与 T08 比对](odometry.md) |
| 惯性测量 | `commissioning.imu_capture` 检查[静置和六面记录](imu_capture.md)，`control.fusion_replay` 以[生产估计器](fusion_replay.md)核对融合回放 |
| 端到端 | `telemetry.e2e` 用生产运行时、SDK Mock 和 Host，检查五个相位的 M2 缺路及关断、丢帧、过期、积压和回放 |
| 实机复核器 | `telemetry.session` 注入证据负例。实际数据另按[复测说明](session.md)使用两个独立目录 |
| 标定与实物验收 | `commissioning.calibration` 与 `commissioning.hardware` 复核来源、有效期、误差、独立审核和证据复用 |

目标构建同时检查 1.1.0 应用描述符、诊断编码与事件源文件的实际链接。
QEMU 分别验证旧文本和 FB1。实板需保留端口绑定、应用写入范围与读回摘要，
核验启动身份，使用同一份原件重新生成记录、指标和 CSV，再进行第二次接收。
真机原件、签收材料、设备身份和固件留在仓外。

## 模型与现场的边界

QEMU 使用同一二进制，临时虚拟 eFuse 仅设置 S3 BLK2 位 128 的校准格式。空白模型缺转换事件，SDK 构造函数会等待 ADC 自校准。产品在 ADC 单元上电后检查 SENS 块可读性，缺失即报告不可用。模型不能证明模拟输入、电机、I²C、超声、看门狗物理复位或电气时序。预期缺少 I²C 从机、ADC 及回波。验收要求稳定进入 IDLE、连续周期增长、无授权、无写入、全关断 API 成功且没有超期或崩溃。故意破坏日志中的关键字段必须被判定器拒绝。

有动力验收须按[硬件矩阵](hardware_acceptance.md)复核 H01、H02、H03a，
保留独立物理停机和外部测量证据。GPIO3/46 复位、H 桥电流、
M2 历史异常、轮位与倍率、轴向和偏置、分压比、超声异常与电平、堆栈、
总线负载、最坏时延及实车停止距离均待核验。
上游[悬空试验](migration.md)没有验证本版 PI、占空比限制及带载响应。

T07/T08 的 CSV 只有列名。[合成样本](../tests/acceptance/check_bench.py)
仅验证[离线计算器](../tests/acceptance/bench.py)。未来取得外部记录后，
可用 `python3 tests/acceptance/bench.py T07 measurements.csv` 复核轮速，
将 `T07` 换为 `T08` 复核里程。
当前 X 型麦轮只采用名义几何和刻度，前进、转向、横移均需独立真值才能签收。
