# 只读采集、回放和导出

在 `fishbot-chassis` 下按[构建指南](build.md)准备 Python 3.12 环境。
只有 `ports` 和 `capture --port` 使用 pySerial 3.5。文件导入及离线处理
只用标准库和仓内的[解码器](../tools/telemetry/protocol.py)与分析代码。
以下示例把每次结果留在仓外独立的新目录。已存在的输出目录会被拒绝。

`tools.telemetry` 只读，兼容当前 serial 和历史 observe 的 FB1 记录。
使用同一端口前先断开[工作台](station.md)。工作台导出的 JSONL 可用于
波形回放，逐字节重解码需要此处采集的原始数据。

## 采集

先枚举适配器，再按具体端口或唯一 USB 匹配接收。第一条命令不会打开设备。

~~~powershell
$e = '../../fishbot-evidence'
python -B -m tools.telemetry ports
python -B -m tools.telemetry capture --port COM5 --seconds 60 --out "$e/run1"
python -B -m tools.telemetry capture --port auto --usb 1a86:7523 --out "$e/run2"
~~~

- 默认读取 60 秒，115200 波特，8N1，无软硬件流控。串口只在接收期间独占，
  不下发命令，不握手，不发送回执，不重置设备。打开前将 DTR 和 RTS 设为
  `False`，打开后不再操作控制线。操作系统及适配器仍可能在打开时改变电平，
  见 [pySerial 的串口说明][port]。
- 可用 `--location`、`--serial-number` 和 `--usb VID:PID` 组合过滤
  [适配器信息][ports]。
  候选多于一个立即退出。无匹配或连接异常默认最多重试两次，
  可用 `--retries 0` 关闭，最高 10 次。重连沿用已知适配器标识，
  无 USB 序列号和位置时只尝试同名串口。断线结束当前段，记录残包与断点。
- 适配器标识不证明底盘身份。已知目标可加 `--device-id` 和 [FB1](telemetry.md)
  身份帧的 32 个十六进制字符，采集后逐段核对。串口同一记录内底盘标识改变，
  或与指定标识不符，均保留记录并报告 `device_mismatch`。
- 到时若已有半行，继续逐字节等到 LF，最多额外等待约 250 ms 加最后一次读取。
  无终止符则标记 `truncated`。首行疑似缺头会标记 `partial_head`。
  设备仍在输出而截取到旧版六行报告的一部分时，记录 `legacy_head` 或
  `legacy_tail`，不据此构造完整报告。中间缺行、错序、CRC 错误或乱序帧均报错。
- `--chunk-size` 为每次读入字节上限，默认 512，可选 1 至 65536。
  先写原始字节及分块索引，关闭端口后分析。串口读超时约 50 ms。
  Ctrl+C 中断接收后仍尝试归档已有前缀。磁盘不足或进程被杀时可能仅剩前缀，
  未完成的清单保持 `complete=false`，不可冒充完整证据。

已有记录可直接输入文件，管道使用 `--input -`。文件和标准输入读到 EOF。
来源标记可选 `recording`、`mock`、`sil`、`qemu`、`synthetic` 或默认
`unknown`。复测已有采集目录请用下节的 `replay` 保留断点及身份。

~~~powershell
python -B -m tools.telemetry capture --input "$e/run1/raw.bin" `
    --origin recording --out "$e/import"
~~~

## 从原件重算

以下命令均先校验输入目录的文件大小、SHA-256 和必要成员，再从
`raw.bin` 与 `arrival.jsonl` 重放。三者都生成新的完整输出目录，
保留初始 `capture_id` 并引用上一份清单摘要。原件不变，断点重新送入解码器。

~~~powershell
python -B -m tools.telemetry replay "$e/run1" --chunk-size 1 --out "$e/check"
python -B -m tools.telemetry analyze "$e/run1" --segment 0 `
    --from-us 1000000 --to-us 5000000 --out "$e/window"
python -B -m tools.telemetry export "$e/run1" --out "$e/csv"
~~~

- `replay` 默认快速运行。加 `--speed 2` 在终端按设备时间两倍速显示，
  加 `--step` 按回车逐帧显示。显示在导出后进行，不改变统计，不打开串口。
- `--segment` 从零编号。时间窗单位为设备单调微秒，含起点，不含终点。
  帧索引与采样按 `tx_us` 过滤，旧文本使用设备毫秒日志时间。
  故障分析按事件发生时刻 `at_us` 或首故障 `first_done` 纳入迟到记录。
  保留必要的窗外身份和异常上下文，防止遗漏两采样之间的读错。
  `records.jsonl` 与完整性质检始终覆盖原流。跨启动或重连分段独立计算。
- `analyze --references 文件.csv` 可载入已对齐的独立参考，
  复制为 `references.csv` 并记录摘要。格式与指标见[离线分析](analysis.md)。
  复算残差时需再次传入相同的参考和窗口。
- 相同输入、源码、配置、参数和分段时，规范化记录、指标和 CSV
  应逐字节相同。完整性校验只能发现内容不一致，不能证明来源可信。

## 结果判读

| 文件 | 主要字段及用途 |
|---|---|
| `manifest.json` | 归档版本、采集 UUID、来源与参数、串口连接、UTC 窗口、设备分段、各文件 SHA-256 与字节数 |
| `raw.bin`、`arrival.jsonl` | 原始字节、每块偏移与长度、Host 读取时的单调纳秒时间、打开与断线事件 |
| `records.jsonl` | 按到达顺序保存成功帧、旧文本元数据、错误及其原始字节区间。单位和字段见[协议](telemetry.md) |
| `quality.json`、`issues.jsonl` | 有效率、按段类型数量、拒收原因、帧号缺口、异常字节位置、设备丢失与漏周期累计量 |
| `frames.csv` | 所选窗口内每条记录的段号、偏移、长度、序号、发送时间和质量码 |
| `encoder.csv`、`imu.csv`、`battery.csv`、`sonar.csv` | 分源波形和质量码 |
| `timing.csv`、`health.csv`、`faults.csv` | 采样时序、全周期累计统计及故障时间线 |
| `metrics.json`、`report.html` | 分段指标和可离线浏览的交互图表，长记录的内存开销随绘图点数增长 |

`valid_ratio` 为有效结构帧和完整旧报告占这些记录与解码错误总数的比例。
没有可计算的分母时为 `null`。帧号缺口另计，避免重复计入 CRC 失败。
`samples_dropped`、`events_dropped`、`missed` 是设备最新健康帧的累计值，
分别表示设备丢弃的采样、事件与控制漏周期。完整采集也可能包含真实设备故障。

| 退出码 | 解释 |
|---|---|
| 0 | 采集或重放完成，未发现归档缺口。仍须看传感器有效位、故障和工况 |
| 1 | 归档可核验但不完整。按 `reasons` 和 `issues.jsonl` 排查身份缺失、无帧、断流、损坏、尾部残包或帧号缺口 |
| 2 | 参数、设备选择、摘要、磁盘或分析错误。查看标准错误及残留前缀 |
| 130 | 在接收之外中断执行，检查清单是否已完成 |

V1.0 中途接收若缺启动身份，保留完整六行报告并标明 `missing_identity`。
旧 `LAB L1` 只核对行格式，记为 `legacy_shape_only`，不猜测单位。
即使 `complete=true`，仍需独立审核硬件和标定证据。

[port]: https://pyserial.readthedocs.io/en/latest/pyserial_api.html
[ports]: https://pyserial.readthedocs.io/en/latest/tools.html
