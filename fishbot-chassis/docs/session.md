# 一分钟静态串口复测

[静态复测判定器](../tests/acceptance/telemetry/check_session.py)离线核对
V1.1.0 的一次稳定窗口、一次独立回放和本次部署的身份。它不会打开串口、
操作控制线或更新固件。启动过程另行保留，避免把未就绪的首帧混入静态统计。

在 `fishbot-chassis` 目录执行。先按[采集说明](capture.md)选择已绑定的端口，
以下示例用 COM5。设置 `DEVICE_ID` 为独立核对过的 32 位十六进制设备摘要，
`APP_SHA256` 为实际按应用长度读回并计算的 64 位十六进制摘要。
`PACKAGE` 指向 [qualify](build.md) 导出的同一提交的工件目录。
使用新的仓外路径，保留失败的采集与回放目录。

~~~bash
python -B -m tools.telemetry capture --port COM5 --seconds 60 \
  --device-id "$DEVICE_ID" --out ../../fishbot-evidence/window
python -B -m tools.telemetry replay ../../fishbot-evidence/window \
  --chunk-size 1 --out ../../fishbot-evidence/replayed
python -B tests/acceptance/telemetry/check_session.py \
  ../../fishbot-evidence/window ../../fishbot-evidence/replayed "$PACKAGE" \
  --device-id "$DEVICE_ID" --readback-sha256 "$APP_SHA256"
~~~

## 如何核对证据

- 接受一次直接串口连接、一个启动段、无时间裁剪的原始采集和其直接回放。
  保持串口默认来源标签。文件、管道、模拟标签、重连、切段和断流不能通过。
  两份清单的采集 ID、连接、父清单摘要、逐文件大小和 SHA-256 必须一致。
  工具还会在临时目录用 997 字节分块重解码和重新导出，再核对各文件。
- 交叉检查 [FB1](telemetry.md) 身份、Git、板型、SDK、版本、配置和设备摘要。
  模式须与工件清单一致。当前 serial 对应 1，历史 observe 对应 0。
  静态复测期间两者均须无许可、未签收。
  传入工件目录时核对应用字节、清单及二者在 `SHA256SUMS` 中的条目。
  也可只传 `build-manifest.json`，此时仅比对清单声明和外部读回摘要，
  输出 `package_checked=false`。摘要一致不能独立鉴别记录或仪器来源。
- 此脚本针对名义 60 秒稳定采集。窗口可从任意帧中途开始，按完整秒计，
  Host 数据到达跨度和设备采样跨度都需覆盖至少 59 秒，至少收到
  59 份身份、59 份健康和 1180 帧采样。两次相邻同类秒报间应有 20 帧采样。
  丢帧、诊断丢弃、事件溢出和控制漏周期分别核对。更短、启动中或变化中的
  数据仍可使用通用回放工具分析。
- 核对静态 IDLE、无许可、软件关断、无故障、四路原码有效且观测窗口中
  计数和轮速未显示变化。检查释放相位、提交时序和[原有截止要求](safety.md)，
  核对传感器质量、阶段位、序号与时间。重复源只计一次。
  按[原有公式](telemetry.md)复算芯片轴换算、超声距离、分压值和可见的
  连续电压滤波步进。相对误差容差 `5e-7` 只补偿单精度计算舍入。
  栈和堆余量按观测最小值报告，零值标为缺证。

## 读取结果

标准输出为 JSON。每个可定位的问题包含首次原始字节偏移和出现次数。
`sample_hz` 和 `max_tx_gap_us` 来自 20 Hz 诊断样本发送时刻。
`latest_health` 的峰值、分位桶上界及失败计数覆盖本次启动以来的控制周期。

| 退出码 | verdict | 处理 |
|---|---|---|
| 0 | PASS | 本次静态串口窗口符合以上检查 |
| 1 | DATA_ERROR | 先查 `error` 或 `issues`，保留原件复现 |
| 2 | IDENTITY_ERROR | 核对身份、来源、工件和回放关联 |

本判定器不发放硬件资格，始终报告 `physical_shutdown=NOT_VERIFIED`、
`hardware_qualification=NOT_ISSUED`。电平、电流、实际位移、绝对误差、
总线负载及独立停机仍需[外部证据](hardware_acceptance.md)。
回归入口为 `python -B tests/acceptance/telemetry/test_session.py`。
