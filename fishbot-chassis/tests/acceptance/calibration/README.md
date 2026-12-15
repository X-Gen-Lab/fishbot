# WP05 标定证据与复算

从 `fishbot-chassis` 目录运行。所有命令均离线，`calibrate.py` 只向标准输出写
JSON。原件、批次、摘要台账和报告留在仓外。产品仍由
[三份配置](../../../docs/configuration.md)生成。候选、审核、撤销和
[SIL 模型](../../sil/model.json)均不写入产品，不签发运动或硬件许可。

## 只有串口记录时

~~~bash
tool=tests/acceptance/calibration
python3 -B "$tool/calibrate.py" inspect /path/to/capture
~~~

`inspect` 先用 WP03 校验归档摘要，再按段列出身份、采集 ID、来源和缺口。
报告引用同一份 WP04 统计，包含 M1–M4 原始计数、芯片坐标系六轴、
滤波前引脚电压、回波宽度、无回波数和原因计数。空值保留，不能补零。
缺外部真值、冻结计划和独立留出批次时，四项均为 `evidence_insufficient`。
该入口只用标准库，退出码 0 表示成功生成观察报告。

## 先用合成数据复验

辨识与复核使用项目已有的 `jsonschema`。以下 Bash 命令生成仅限合成的
两次修订，首次模拟独立审核与撤销，然后换批次复测。时间固定用于复现。

~~~bash
tool=tests/acceptance/calibration
python3 -B "$tool/test_calibration.py" -v
work=$(mktemp -d)
for kind in encoder imu voltage sonar
do
    python3 -B "$tool/calibrate.py" template "$kind" > "$work/$kind.json"
    python3 -B "$tool/test_calibration.py" --demo "$kind" "$work/$kind"
    python3 -B "$tool/calibrate.py" validate "$work/$kind" \
        --as-of 2026-02-01T00:00:00Z > "$work/$kind-report.json"
done
~~~

模板里的 `null` 表示待填，不能作为实测数值。示例阈值、日期、姿态和审核
身份只用于测试。复验报告的 `history` 应依次为 `revoked`、`reviewed`，
来源为 `synthetic`。当前时间已过有效期时，去掉 `--as-of` 会得到 `expired`。

## 一台设备的一项参数如何归档

[版本 1 Schema](evidence.v1.schema.json)约束结构。
[校验器](evidence.py)另查时间、单位、独立性和摘要等跨文件条件。
每个目录对应一个来源、设备和类别。以下用 `fit-a` 和 `hold-a` 作为批次 ID。

~~~text
package.json
capture-fit-a.json
capture-hold-a.json
telemetry/fit-a/manifest.json   （实机需此目录下的完整 WP03 原件）
telemetry/hold-a/manifest.json
~~~

1. 在采集前从 `template` 输出取 `package` 对象保存为 `package.json`。
   首个 `revisions[].plan.previous_sha256` 置空。填入 `scope` 的来源、
   设备标识、板卡和部件修订、工况、固件 Git SHA、配置 SHA-256。
   工况写明温度、负载和适用范围。来源只能取 `device`、`synthetic`、
   `mock`、`sil` 或 `qemu`。计划还要指定操作者、冻结与截止时间、
   两个不同的批次 ID、各批最少有效样本数、同步误差上限和各项阈值。
   在 `limit_source` 记录依据编号、版本与条款。所有时间使用 UTC 整秒
   `YYYY-MM-DDTHH:MM:SSZ`。保留 `fishbot-v1` 与 `retain_all`。
2. 执行 `python3 -B "$tool/calibrate.py" hash "$dir/package.json"`，
   将 `plan_sha256` 固定在独立台账及两份采集记录中。先拟合，再独立采集
   留出批次。每份 `capture-批次ID.json` 使用模板的 `capture` 对象，
   抄入同一 `scope` 和操作者，填入 `capture_id`、首样本 UTC 时间
   `captured_at`、仪器与时钟信息。保留配对原始值和所有异常。
3. 实机 `telemetry` 填入原始串口归档的 `manifest_sha256` 和 `segment`。
   只接受完整的直接串口归档，原件内容、身份、时窗和来源均需符合计划。
   校验时重新解码 `raw.bin`，按 WP04 规则去重、核对各源原始值和有效性。
   留出与拟合不能复用采集 ID、原始字节或同一次启动的重叠时间段。
   其余来源将 `telemetry` 置空，参考来源仅可为 `synthetic`。
4. 分别对两个采集文件执行 `hash`，把原始字节的 `sha256` 写入当前修订的
   `fit_sha256`、`holdout_sha256`。执行
   `python3 -B "$tool/calibrate.py" validate "$dir"`。模型只拟合第一批，
   两批均复算残差和上界。`candidate` 可反查计划、仪器、批次、原件摘要、
   起止时间和每条残差的设备时间。更换阈值、筛选规则或算法要重新冻结和
   采集，已有留出批次不能再用。
5. 对 `reviewable` 的候选，由独立复核者核查身份、原件、外部参考和适用
   范围。照模板填写 `review`，绑定 `candidate_sha256`，记录审核人、
   时间、`accept` 或 `reject` 及理由和异议。再次复算，保存报告和最新
   `revision_sha256`。撤销时在同一修订中填写 `revocation`，绑定
   `review_sha256` 并记录执行者、时间、原因和影响范围。再归档新摘要。
6. 修订只追加，下一份计划的 `previous_sha256` 引用上一份完整修订摘要。
   历史中的 `superseded_by` 指出替代版本，只有末项可作为当前候选。
   独立保留每个归档版本和最新摘要。查询时传入来自当前台账的独立
   `scope` 文件和最新摘要，才能发现换件、环境变化及整包回滚。

~~~bash
python3 -B "$tool/calibrate.py" validate "$dir" \
    --context "$scope_file" --expect-revision "$latest_digest"
~~~

省略 `--context` 时 `scope_checked=false`。省略 `--expect-revision` 时只检查
包内链条。结构化摘要使用排序键、无多余空白的 Python JSON 编码后计算
SHA-256。哈希只能发现内容变化，无法证明操作者身份、独立性、冻结时间
或原始档案真实性。人工或独立审计仍需核对这些事实。

## 时间、单位与判据

设备与外部仪器分别记录单调微秒 `t_us`、`ref_us`。同一对时刻可以对应
多个插座。编码器 `t_us` 是采样结束时间，`start_us` 与 `ref_start_us`
对应测量起点，两个端点均核对同步误差。其余使用各源时间。时钟写明
`method`、`offset_us` 和 `uncertainty_us`。每对样本都须满足
`abs(t_us - ref_us - offset_us) + uncertainty_us <= max_sync_us`。
仪器需有独立编号、校准日期和有效期。实机参考仅可为 `external`，
必须以模板所列单位给出正的绝对误差上界。

正常行按 `sample` 填写全部字段，`status=ok`。异常行只保留双时间戳和
`status`，可取 `missing` 或 `saturated`。超声另有 `no_echo`、`multiple`
和 `out_of_range`。无效率按全部配对行计算，离群有效值不剔除。
实机时间窗内不能省略源样本或跨越未解决的缺口。

- **编码器**按外部证据给 M1–M4 标注 FL、FR、RL、RR 和有符号转数、
  位移。两批都需正反向。32 位起止计数取模差，过原点分别拟合每转计数
  与米每计数。逐行核对拟合刻度与名义 1980 的最大计数偏差，另核对
  位移误差。1980 已含四倍频。
- **IMU** 静态窗至少两点。按 ±x、±y、±z 的独立重力姿态拟合右手轴序和
  符号，报告芯片坐标零偏、窗内样本标准差和首末漂移率。核对重力向量
  误差、扣除零偏的角速率模、最大标准差与窗均值最大差。最大采样间隔
  倒数的一半只作采样带宽提示。
- **电压**用 `pin_mv` 配对独立 `reference_v`。两批各至少三个不同输入和
  参考点，最小二乘拟合斜率和截距，禁止外推。残差单位为伏特。
- **超声**用 `echo_us` 配对独立 `reference_mm`，多点与留出方法同电压。
  超时、无脉冲、多脉冲、缓冲区饱和和越界保留原始原因。残差单位为毫米。
  历史约 30 cm 读成 75 mm 仅作异常线索。

每批报告均值、均方根误差、样本标准差与最大绝对残差。外部误差上界
叠加到对应残差，计数按最不利转数分母传播。噪声、窗间漂移和无效率直接
与阈值比较。所有指标均以不超过限值为合格。`se_*` 是独立同方差假设下
的估计标准误差，不涵盖系统偏差、相关噪声或全带宽性能。

| `validate` 结果 | 退出码与解释 |
|---|---|
| `invalid_format` | 2，JSON、字段、单位或文件错误 |
| `evidence_insufficient` | 1，原件、真值、同步、身份、覆盖或摘要链不足 |
| `metrics_failed` | 1，`candidate.failures` 列出不达标项 |
| `rejected`、`expired`、`revoked` | 1，审核否决、有效期结束或撤销 |
| `reviewable`、`reviewed` | 0，材料可复核，或绑定的审核记录已复算一致 |
