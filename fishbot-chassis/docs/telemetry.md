# FB1 只读诊断协议

在同一启动段内，先看 `identity` 确认来源，再看 `health` 定位故障和记录缺口。
用 `event` 找出短暂异常的发生时刻，用 `sample` 查看附近的原码和估计值。
例如 M2 读取失败会留下 `raw_valid=0xD`，其余三个插座仍有读数。
这时整组轮速估计失效。原始计数的有效零增量和故障时的缺测必须分开处理。

设备通过 UART0 以 115200、8N1 输出，接收诊断数据无需发送任何字节。
FB1 只传值，不携带命令、私有令牌或 SDK 句柄。
反向通道独立使用 [FBV1 速度协议](station.md)。
软件确认不能证明桥端电平或电流，详见[关断证据](safety.md)。

## 从字节流取帧

[编码器](../components/chassis/telemetry.c)逐字段写入小端字节。
一行由 5 个 ASCII 字节 `@FB1 `、标准 Base64 和 LF 组成。
最后一个前缀字节为空格。Base64 保留必要的 `=` 填充，无内嵌空白或换行。
串口输出可将 LF 转为 CRLF，结尾的 C 字符串 NUL 不上线路。

解码后依次为 24 B 头、固定长度负载、4 B 小端 CRC。
CRC-32/ISO-HDLC 覆盖头与负载，初值和最终异或值均为 `0xffffffff`，
逐字节按最低位在先处理，反射多项式为 `0xedb88320`。
前缀、Base64 字符、行尾及 CRC 本身都不参与计算。

下表中偏移从头部 0 开始。各类负载表另以负载首字节为 0。
均无对齐填充。类型 `B H I Q` 分别为 1、2、4、8 B 无符号整数，
`h i` 为 2、4 B 有符号补码，`f` 为 IEEE 754 binary32。
数字前缀是连续元素个数，`Ns` 表示 N 个原始字节。位号从最低位 0 开始。
时间均用同一启动内的设备单调微秒。Host 收到数据块的时间使用另一时钟。

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 0 | `version` | B | 1，独立于固件版本 |
| 1 | `kind` | B | 1 身份、2 采样、3 健康、4 事件 |
| 2 | `payload_length` | H | 仅负载的字节数 |
| 4 | `boot_id` | Q | 非零诊断启动标识，不保证全球唯一 |
| 12 | `frame_seq` | I | 四类帧共用，首帧 1，模 2³² 递增 |
| 16 | `tx_us` | Q | 取到副本后、编码和控制台写入前的时刻 |

[Host 解码器](../tools/telemetry/protocol.py)保留原始偏移和长度，含行尾。
未知版本或类型、非规范 Base64、长度或校验错误、非法枚举、
交织在日志中的帧和末尾残行只记错误。单行上限 1024 B，含可选 CR、不含 LF。
超长丢至下一 LF，下一完整行重新解析。变更布局必须升级协议版本。

同一段内计算相邻已接收帧序号的模 2³² 差 `d`。
`d=0` 为重复，`d≥2³¹` 为乱序，两者均不推进已接收位置。
顺序推进而设备时间回退、启动标识改变、身份内容改变或接收器重连时分段。
连续段内 `d>1` 记 `frame_gap=d−1`。中途接入时无法由首个序号推断丢失数量。
设备为每次尝试编码分配序号，故序号缺口也可能来自编码或控制台输出失败。

## 1 身份 identity · 174 B

除 `device_id` 外的定宽字符串均为非空可打印 ASCII。
不足宽度时在右侧补零，正好占满无需终止符。超宽拒绝编码。

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 0 | `device_id` | 16s | eFuse 默认 MAC 原序 6 字节的 SHA-256 前 16 字节 |
| 16 | `git` | 40s | 生成配置时的 Git HEAD，小写十六进制或 `unknown` |
| 56 | `config` | 64s | 三份产品配置的规范化 SHA-256，小写十六进制 |
| 120 | `fw` | 12s | 应用版本 |
| 132 | `sdk` | 24s | 应用描述符中的 ESP-IDF 版本 |
| 156 | `board` | 12s | 板型 `4WD V2` |
| 168 | `period_us` | I | 控制周期 10 000 µs |
| 172 | `mode` | B | 1 表示串口接收已启动，0 表示旧版只读或启动失败后降级为只读 |
| 173 | `commissioned` | B | 设备标定签收标志，当前产品为 0 |

MAC 读取失败、全零、全 FF 或摘要失败均输出 16 个零。
Host 将全零识别为 `null`，其余输出 32 位小写十六进制文本。
设备摘要可供资产核对，不能用于鉴权。未知设备或来源不可签收。
[配置生成器](../tools/configure.py)按 `board`、`chassis`、`calibration`
三个键组合 JSON，排序键并紧凑序列化后计算摘要，SIL 模型不参与。
Git 字段本身不能证明工作区干净，交付还须[独立复建](verification.md)。

## 2 采样 sample · 207 B

每帧含最新[控制快照](../components/common/include/fishbot/snapshot.h)
及独立读取的服务域副本。两者可能来自不同时刻。
每 50 ms 读取一次快照，通常跨过约五个控制周期。
采样间隔不能直接当作控制周期，重复读到同一源也不能算作多次测量。

### 控制与编码器

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 0 | `cycle` | I | 已执行控制事务号，首周期 1，饱和后不再递增 |
| 4 | `release` | Q | 计划释放时刻 |
| 12 | `start` | Q | 四路读取开始时刻 |
| 20 | `end` | Q | 四路读取结束时刻 |
| 28 | `sample_us` | Q | 控制发布检查时刻 |
| 36 | `previous` | Q | 控制器最近接纳的编码器端点，可等于本次 `end` |
| 44 | `raw_counts` | 4I | M1–M4 映射前的本次计数，模 2³² |
| 60 | `measured` | 4f | 四路控制估计轮速，m/s，由 double 转为 float |
| 76 | `commit_us` | I | 本次控制调用内的提交耗时，含调用内关断重试 |
| 80 | `wakes` | I | 本次唤醒通知数，0 可表示超时，积压时合并执行 |
| 84 | `raw_valid` | B | 原始成功位，位 0–3 对应 M1–M4 |
| 85 | `valid` | B | 逻辑反馈有效位，估计无效或快照过期时为 0 |
| 86 | `boot` | B | 启动阶段 |
| 87 | `state` | B | 控制状态 |
| 88 | `reason` | B | 停止或锁存故障的原因 |
| 89 | `flags` | H | 位定义见下表，保留位为 0 |
| 91 | `failed_wheel` | B | 单路可定位时为 1–4，未知或多路为 0 |
| 92 | `write_mask` | B | 本周期已完成的逻辑写入位 |
| 93 | `fault_write_mask` | B | 首次进入故障时的逻辑写入位 |
| 94 | `off_failed_mask` | B | 本次启动以来发生过关断失败的物理插座位 |
| 95 | `write_failed_mask` | B | 本次启动以来发生过写入失败的物理插座位 |
| 96 | `applied_ticks` | 4h | 各插座最近 SDK 确认的有符号比较值，单位 tick |

未签收时逻辑顺序与插座顺序相同，机械轮位未知。
仅在 `fresh` 为真且对应原始位有效时才使用本次计数。
首个完整端点只建立基线。后续使用轮速需 `odom_valid` 为真且 `valid=0xF`。
轮速来自相邻接纳端点，已按[名义标定](../config/calibration.json)
对 M1–M4 分别应用 +、−、+、− 方向和 0.000076159 m/计数。
不得再次乘方向、四倍频或减速比。模差恰为 2³¹ 时方向有歧义。

| 位 | Host 布尔字段 | 为真时的含义 |
|---:|---|---|
| 0 | `fresh` | 读控制副本时距发布不足 150 ms |
| 1 | `commit_valid` | 提交计时有效，时间回退时清零 |
| 2 | `odom_valid` | 本次反馈估计有效 |
| 3 | `imu_fused` | 有效估计采用了 IMU |
| 4 | `off_requested` | 已请求整组关断 |
| 5 | `disabled` | 最近一次整组关断回调成功 |
| 6 | `off_failed` | 本周期至少一次控制器关断失败 |
| 7 | `timing_failed` | 本周期发生时序错误 |
| 8 | `commissioned` | 配置已签收 |
| 9 | `permitted` | 读取时操控许可检查成立，独立于标定签收位 |
| 10 | `physical_off_confirmed` | 独立物理确认，当前产品始终为假 |
| 11 | `after_grant` | 本机 ARMED 采样的 `end` 严格晚于本次许可授予时刻 |

位 11 仅在 `fresh`、`permitted` 同时为真且状态为 ARMED 时可置位。
旧固件该位为 0。此位不改变帧长、采样端点、命令截止时间或设备的许可校验。
使用此位的固件需配套新版工作台，旧解码器会拒绝置位的帧。
过期保留原始掩码和故障证据，但清除反馈、里程、融合和许可有效性。
`disabled` 与 `off_failed` 可同时为真，例如同一周期先失败后恢复。

以下枚举与[公共类型](../components/common/include/fishbot/types.h)一致，
每行从左到右按编号递增，省略 `FB_` 前缀。

| 字段 | 编号 | 含义 |
|---|---|---|
| `boot` | 0–3 | STARTING、DRIVE_READY、WORKER_READY、READY |
| `boot` | 4–7 | DRIVE_FAILED、WORKER_FAILED、TIMER_FAILED、WDT_FAILED |
| `state` | 0–5 | BOOT、IDLE、ARMED、RUN、STOP、FAULT |
| `reason` | 0–4 | OKAY、REVOKED、DISCONNECTED、EXPIRED、BAD_COMMAND |
| `reason` | 5–9 | BAD_CONFIG、TIMING、BAD_SAMPLE、STALLED、ESTOP |
| `reason` | 10–13 | WRITE_FAILED、OFF_FAILED、STOP_TIMEOUT、BAD_MATH |

### 传感器

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 104 | `imu_us` | Q | 上次读到完整六轴帧时的轮询时刻 |
| 112 | `sonar_us` | Q | 最近已完成测量的触发时刻，触发失败时记尝试时刻 |
| 120 | `battery_us` | Q | ADC 读取尝试时刻 |
| 128 | `imu_seq` | I | 完整六轴帧序号 |
| 132 | `sonar_seq` | I | 已完成的回波结果序号，含失败 |
| 136 | `battery_seq` | I | ADC 尝试序号，含失败 |
| 140 | `accel_raw` | 3h | 芯片 X、Y、Z 加速度原码 |
| 146 | `gyro_raw` | 3h | 芯片 X、Y、Z 角速度原码 |
| 152 | `adc_raw` | i | ADC 原码 |
| 156 | `adc_mv` | i | 校准换算的引脚电压，mV |
| 160 | `echo_us` | I | 按时、唯一、未饱和的高脉冲宽度，µs |
| 164 | `accel` | 3f | 同轴序加速度，m/s² |
| 176 | `gyro` | 3f | 同轴序角速度，rad/s |
| 188 | `range_m` | f | 由脉宽换算的距离，m |
| 192 | `unfiltered_v` | f | 分压换算后、滤波前的输入估计，V |
| 196 | `voltage_v` | f | 滤波后的输入估计，V |
| 200 | `sensor_valid` | B | 本次各源已取得的测量阶段，见下文 |
| 201 | `echo_reason` | B | 最近一次超声处理结论 |
| 202 | `imu_status` | B | IMU 质量码 |
| 203 | `sonar_status` | B | 超声质量码 |
| 204 | `battery_status` | B | 电压质量码 |
| 205 | `imu_kind` | B | 0 未知、1 MPU6050、2 LSM6DS3TR-C |
| 206 | `led_failed` | B | 1 表示 LED 更新失败 |

`sensor_valid` 位 0–4 依次表示六轴原码、ADC 原码、引脚 mV、
唯一脉宽、滤波前输入估计已取得。**先看位，再看质量和时间。**
例如超量程时仍可能有脉宽，电压越界仍可留下原码和 mV。
IMU 读错时可保留旧原码、时间和序号，同时清除位 0。

三个 `*_status` 均采用以下质量码。仅 0 可进入有效物理量统计。

| 值 | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| 含义 | 有效 | 设备缺失 | 访问失败 | 无回波 | 越界 | 过期 | 未就绪 |

原状态为成功时，时间为零、晚于读取时刻或年龄达到上限都失效。
IMU、超声、电压的上限分别为 50、250、500 ms。已有显式错误优先。
源序号模 2³² 递增，以分段、源序号和时间识别重复数据。
源序号可能因诊断降采样而跳跃。单凭跳跃不能判定传感器漏读。

- [六轴解码](../components/sensing/sensing.c)沿芯片轴序，未变换到车体系。
  两种 IMU 名义量程均为 ±2 g、±250 °/s。
  MPU6050 原码分别乘 `9.80665 / 16384`、`0.01745329252 / 131`。
  LSM6DS3TR-C 分别乘 `0.000061 × 9.80665`、
  `0.00875 × 0.01745329252`。固件使用单精度运算。
- [电压采集](../components/sensing/battery.c)要求原码在 1–4094、
  引脚电压在 1–3300 mV。参考分压比 5.02 尚未实测。
  `unfiltered_v = adc_mv × 5.02 / 1000`，首个有效值直接初始化滤波器。
  此后加上新值与旧滤波值之差的 1/4。读取、校准或范围检查失败后重新初始化。
- [超声处理](../components/sensing/sonar.c)每次只发布一个完成结果。
  距离按 `echo_us × 0.0001715` 计算，接受 0.02–4.0 m。
  轮询时距触发达到 70 ms 即按超时处理，覆盖迟到结果。

| `echo_reason` | 按编号递增的含义 |
|---|---|
| 0–3 | 未就绪、成功、超时、无高脉冲 |
| 4–7 | 多脉冲、接收缓冲饱和、距离越界、启动接收失败 |
| 8–11 | 触发失败、复位接收器失败、打开失败、缓冲区不匹配 |

缺失的距离和电压可编码为安静 NaN（位型 `0x7fc00000`）。
Host 仅在距离或滤波电压的质量码非零、滤波前输入的位 4 清零时，
将对应 NaN 转为 JSON `null`。无穷值及其余非有限数拒收。
零值或有限旧值都不能代替质量判断。

## 3 健康 health · 183 B

[发布器](../components/chassis/snapshot.c)维护自本次启动以来的统计，
诊断任务复制控制状态和直方图，再读取资源余量。
峰值来自整个观测期，可能分别发生在不同周期，不能相加求事务耗时。

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 0 | `cycle` | I | 取统计时最新发布的事务号 |
| 4 | `missed` | I | 控制任务累计漏周期 |
| 8 | `worst_us` | I | 各次控制检查距计划释放的最长实测耗时 |
| 12 | `observations` | Q | 各时间桶计数之和 |
| 20 | `p50_us` | I | 第 50 百分位所在桶的排他上界 |
| 24 | `p95_us` | I | 第 95 百分位所在桶的排他上界 |
| 28 | `p99_us` | I | 第 99 百分位所在桶的排他上界 |
| 32 | `overrun` | I | 达到或超过 10 000 µs 的事务数 |
| 36 | `wake_us` | I | 唤醒延迟峰值，`start − release` |
| 40 | `span_us` | I | 采样跨度峰值，`end − start` |
| 44 | `compute_us` | I | 采样结束到进入发布之间扣除提交的耗时峰值 |
| 48 | `commit_peak_us` | I | 提交峰值，含发布复核触发的额外关断用时 |
| 52 | `copy_us` | I | 进入发布至最终复核的耗时峰值 |
| 56 | `off_failures` | I | 控制器整组关断回调失败次数 |
| 60 | `driver_off_failures` | I | Board 和 Drive 底层关断失败次数 |
| 64 | `timing_faults` | I | 发生时序故障的事务数，每事务最多计一次 |
| 68 | `faults` | I | 控制器进入锁存故障的次数 |
| 72 | `events_dropped` | I | 排队或发送失败的事件总数 |
| 76 | `samples_dropped` | I | 跳过的诊断采样时隙及采样编码或写入失败总数 |
| 80 | `queue_peak` | I | 事件队列最大占用，单位条 |
| 84 | `stack` | I | CPU1 控制任务栈最小剩余字节数 |
| 88 | `service_stack` | I | CPU0 服务任务栈最小剩余字节数 |
| 92 | `diag_stack` | I | CPU0 诊断任务栈最小剩余字节数 |
| 96 | `heap_min` | I | 内部堆最小剩余字节数 |
| 100 | `largest` | I | 读取时内部堆最大连续可用字节数 |
| 104 | `first_cycle` | I | 首故障事务号 |
| 108 | `first_wakes` | I | 首故障通知数 |
| 112 | `first_release` | Q | 首故障计划释放 |
| 120 | `first_start` | Q | 首故障采样开始 |
| 128 | `first_end` | Q | 首故障采样结束 |
| 136 | `first_prior` | Q | 进入该事务前最近接纳的编码器端点 |
| 144 | `first_done` | Q | 首故障事务保留的最后单调检查时刻 |
| 152 | `cause` | i | 定时器或看门狗错误码 |
| 156 | `cleanup` | i | 定时器清理错误码 |
| 160 | `watchdog` | i | 退化循环中的看门狗复位错误码 |
| 164 | `first_counts` | 4I | 首故障的物理原始计数 |
| 180 | `first_valid` | B | 首故障的物理原始有效位 |
| 181 | `first_reason` | B | 首故障控制原因，编码同 `reason` |
| 182 | `first_fault` | B | 1 表示已锁存上述首故障 |

直方图将正常事务按发布检查距释放的耗时分入 100 µs 宽的左闭右开桶，
超期单列最后一桶。其他时序错误未超期时不入桶，故样本数可小于事务数。
取首个累计数量达到目标比例的桶。例如 `p99_us=700` 表示第 99 百分位
在 600–699 µs 桶。无观测时上界为 0，落在超期桶时为 `0xffffffff`。
桶计数和丢失计数均饱和，饱和后只能当作下限。

首故障独立于事件队列，只有 `first_fault=1` 才解释其他 `first_*` 字段。
底层关断失败与控制器关断失败可能对应同一次尝试，两者分别统计。
控制或服务任务未创建时，对应栈字段填 0，不能据此认定栈已耗尽。
资源和最长观测耗时只对已运行的条件成立。

## 4 事件 event · 89 B

[事件记录器](../components/chassis/events.c)在关断尝试、控制事务或服务读数
发布处记账。故障和恢复可发生在两次 20 Hz 采样之间。应按 `at_us` 定位，
按 `event_seq` 核对排队顺序。排队后才发送，`tx_us` 可能明显晚于事发时刻。
仅解释当前来源使用的字段，未使用的字段填零。

| 偏移 | 字段 | 类型 | 定义 |
|---:|---|---|---|
| 0 | `event_seq` | I | 所有来源共用的事件序号，首个为 1 |
| 4 | `at_us` | Q | 事件记录时刻 |
| 12 | `cycle` | I | 关联控制周期，启动或独立服务事件填 0 |
| 16 | `source` | B | 来源，见下表 |
| 17 | `phase` | B | 关断阶段或控制状态 |
| 18 | `mask` | B | 本次失败插座位、编码器原始位或传感器阶段位 |
| 19 | `status` | B | 控制原因、源质量码或 LED 失败标志 |
| 20 | `error` | i | 该次关断的首个 SDK 错误码，控制事件用作标志位 |
| 24 | `related_seq` | I | 恢复对应的最近失败事件序号 |
| 28 | `related_us` | Q | 对应失败时刻 |
| 36 | `raw_counts` | 4I | 控制事件的 M1–M4 原始计数 |
| 52 | `source_seq` | I | 服务源序号或控制通知数 |
| 56 | `source_us` | Q | 服务源采样时刻或控制计划释放时刻 |
| 64 | `accel_raw` | 3h | 加速度原码 |
| 70 | `gyro_raw` | 3h | 角速度原码 |
| 76 | `adc_raw` | i | ADC 原码 |
| 80 | `adc_mv` | i | 引脚电压，mV |
| 84 | `echo_us` | I | 唯一回波宽度，µs |
| 88 | `echo_reason` | B | 超声处理结论 |

| `source` | 触发条件 | 字段解释 |
|---|---|---|
| 1 关断失败 | 每次失败均记录 | `mask` 含该次全部失败插座，整组只记一次 |
| 2 软件恢复 | 同组失败后首次重试成功 | `mask=0`、`error=0`，用 `related_*` 关联 |
| 3 控制 | 初次异常或控制状态变化 | `phase=state`，`mask=raw_valid`，`status=reason` |
| 4 IMU | 初次异常，或质量、原码位变化 | `status=imu_status`，附六轴原码 |
| 5 超声 | 初次异常，或质量、脉宽位、原因变化 | `status=sonar_status`，附脉宽和原因 |
| 6 电压 | 初次异常，或质量、测量阶段变化 | `status=battery_status`，附原码和 mV |
| 7 LED | 初次失败或失败标志变化 | `status=led_failed` |

来源 3 比较原始有效位、控制状态、控制原因、时序及关断失败标志。
任意一项变化即记录本周期原码、`source_seq=wakes` 和 `source_us=release`。
此时 `error` 位 0 为 `timing_failed`，位 1 为 `off_failed`，其余位为 0。
即使首因已锁存，也可以检查后续周期两种标志的变化。

来源 4–6 使用 `mask=sensor_valid`，分别取对应源的序号、时间和原码。
即使源序号未变，状态变化仍会产生事件。多次连续同态错误不重复生成变化事件。

[关断阶段](../components/common/include/fishbot/off_event.h)按三组分别记忆
最近失败。再次失败会更新该组的关联对象，已排队的旧事件保留。
恢复只说明该组的软件操作成功，不能清除控制器锁存的首因。

| 组 | `phase` | 阶段按编号递增 |
|---|---|---|
| 板级 GPIO | 1–3 | BOARD_OPEN、BOARD_CLOSE、BOARD_RELEASE |
| PWM | 4–8 | DRIVE_OPEN、WRITE、FALLBACK、CONTROL、DRIVE_CLOSE |
| 释放后恢复 GPIO | 9 | RESTORE |

阶段 5 为单路归零或对反向桥臂的操作，阶段 6 为写入失败后的整组关断，
阶段 7 对应控制器调用 `fb_drive_off`。恢复事件记录成功重试时的阶段，
与原失败阶段可不同。

队列最多存 32 条，按先进先出消费。队满时已分配序号，丢弃新事件并计数。
失败事件即使丢失，后续恢复仍可带回失败序号与时间。
序号到 `0xffffffff` 后不复用，后续事件均计丢失。
队列与首故障保存在 RAM，复位后只能从已收到的记录追溯。

## 调度与线路预算

[CPU0 诊断任务](../components/chassis/diagnostics.c)每秒安排 20 个
50 ms 时隙。任务起点作为相位零点，每个时隙先处理至多一项附加输出，
再读取最新控制和传感器副本。控制事务号仍为零时不发采样。
任务延迟时跳过过期的采样时隙，保留附加输出的顺序，不回补旧采样。
CPU1 只保存定长副本及统计，不做串口编码或写入。

| 输出 | 每秒相位 ms | 二进制 B | LF 行 B | CRLF 行 B | CRLF 预算 B/s |
|---|---|---:|---:|---:|---:|
| 身份 | 0 | 202 | 278 | 279 | 279 |
| 采样 | 0 起每 50 | 235 | 322 | 323 | 6 460 |
| 健康 | 300 | 211 | 290 | 291 | 291 |
| 事件 | 100、350、550、800，有积压时各发一条 | 117 | 162 | 163 | 652 |
| 文本 | 600、650、700、750、850、950 | — | — | — | 预留 2 048 |

CRLF 行长度为 `5 + 4 × ceil(二进制字节数 / 3) + 2`。
8N1 每字节占 10 位，115200 波特理论上限为 11 520 B/s。
结构化记录按四个事件计为 7 682 B/s，连文本预留共 9 730 B/s，
余 1 790 B/s。身份与采样同槽为 602 B，健康与采样同槽为 614 B，
均超过 50 ms 内的 576 B。相位表描述计划时刻，启动突发、控制台阻塞、
日志交织和故障附加文本都会影响实际间隔，需查看采集记录。

原有六行报告取自该组第一行时保存的副本，组内可夹有 FB1 行。
报告与健康帧的取值时刻不同。旧文本的 `timing.sample_us` 为采样跨度峰值，
对应健康帧 `span_us`。旧文本的 `timing.commit_us` 对应 `commit_peak_us`。
Host 在第六行生成 `legacy_report`，其 `offset` 和 `length` 指向该行。
用 `report_offset` 和 `report_length` 定位整组，包含穿插的其他行。
若板级启动提前失败或诊断任务未创建，可能只有启动文本。

判读缺口时分别看 Host 的 `frame_gap`、设备的 `samples_dropped`、
`events_dropped` 和控制器的 `missed`。发送失败可能同时影响两个统计，
不能将这些数直接相加。事件与样本也不能单独证明控制任务未漏执行。

## 固定向量

[编码测试](../tests/acceptance/telemetry/encoder_test.c)的 `--vectors`
按下表顺序输出 8 行。各帧 `boot_id=0x0123456789abcdef`，
`tx_us=frame_seq × 1000000`。CRC 列给出十六进制数值，在线路上低字节在前。
这些是独立的编码样例，不能用作设备测量或连续控制轨迹。

| 帧序号 | 类型 | CRC-32 | 可核对的字段 |
|---:|---|---|---|
| 1 | identity | `890a8ce0` | 设备摘要字节 00 到 0f |
| 2 | sample | `64d8875f` | 周期 198，`flags=0x37`，首轮 −0.125 m/s |
| 3 | health | `e8cc2b4c` | 298 个观测，P99 桶上界 600 µs |
| 4 | event | `26209dea` | 周期 392，M1、M4 关断失败 |
| 5 | identity | `41e2522b` | 设备摘要全零，Host 取 `null` |
| 6 | sample | `29a139cb` | 周期 598，原始位 0xD，三个缺失浮点量 |
| 7 | health | `6ff5188e` | 观测数 4 294 967 297，首故障原始位 0xD |
| 8 | event | `47b45d2e` | 事件 2 恢复，关联事件 1，失败时刻 3 922 400 µs |

第 4 帧的完整 Base64 如下。拼接三行，前加 `@FB1 `，末尾加 LF，
应得 162 B。解码后负载从字节 24 开始，`event_seq=1`、
`at_us=3922400`、`source=1`、`phase=7`、`mask=9`、`error=-1`。
末四字节为 `ea 9d 20 26`。将首个字符 A 改成 B 而不重算 CRC，
应报告 `bad_crc`，相邻完整行仍能解析。

~~~text
AQRZAO/Nq4lnRSMBBAAAAAAJPQAAAAAAAQAAAODZOwAAAAAAiAEA
AAEHCQD/////AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADqnSAm
~~~

按[构建指南](build.md)配置 Host 的 `build-host` 目录后，
可单独核对编码边界及[逐字段参考值](../tests/acceptance/telemetry/check_vectors.py)。

~~~bash
cmake --build build-host --target encoder_test
ctest --test-dir build-host -R '^telemetry\.(encoder|vectors)$' \
    --output-on-failure --no-tests=error
./build-host/encoder_test --vectors
~~~
