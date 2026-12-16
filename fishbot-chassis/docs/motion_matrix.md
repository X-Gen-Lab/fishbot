# 十方向悬空轮反馈复核

在 `fishbot-chassis` 下运行，`E` 指向仓外试验目录。工具离线读取已解码的
FB1 帧和主机命令旁注，不打开串口。输出必须是仓外新文件。

~~~sh
python -B tests/acceptance/check_motion_matrix.py
python -B tests/acceptance/motion_matrix.py \
    "$E/forward" "$E/reverse" "$E/left" "$E/right" "$E/ccw" "$E/cw" \
    "$E/forward_left" "$E/forward_right" "$E/reverse_left" \
    "$E/reverse_right" --out "$E/wheels.json"
~~~

各目录取不同名称。方向由完整的速度命令决定，与目录名无关。直行和横移
分别取单轴 ±20 mm/s，旋转取 ±102 mrad/s，斜向两轴各取 ±14 mm/s。
未使用的分量为零。多次试验均计入结果，重复使用同一记录会被拒绝。
默认要求十方向齐全。加 `--partial` 可单独复核一组或多组，仍按实际覆盖面
报告 `complete` 和 `missing`。退出码 0 表示所选范围符合目标，1 表示缺项
或未达标，2 表示输入或输出错误。软件结果不授予硬件资格。

## 输入约定

每组目录包含两个文件。工具计算并保存两者各自的 SHA-256。

- `result.json` 是一次固定指令试验的摘要，含 `commit`、`command`
  （按 X、Y、偏航排列）、`requested_ms`、`error`、`run_samples`、
  `peaks`、`change` 和 `last`。成功时错误字符串为空。运行采样数和
  四路绝对输出峰值包含停车请求之后可能在途的 RUN 帧。四路总计数变化
  已按配置校正符号。末帧摘要依次给出状态、原因、禁能标志与四路输出，
  预期为 `[1, 1, true, [0, 0, 0, 0]]`。
- `wire.jsonl` 按接收和实际写入的先后记录，每行一条 JSON。保留
  [FB1](telemetry.md) 解码出的 `identity`、`health`、`sample`、
  `event` 全帧及 `segment`、`frame_gap`、`quality`。核对同一设备、
  固件和当前配置摘要，组内启动号不变，序号连续、时间递增。采样须保留
  `cycle`、`end`、`raw_counts`、有符号的 `applied_ticks` 及有效性、
  写入掩码、许可和关断状态。至少保留两条健康记录。
- 主机每次写入后追加含 `op`、`cycle`、`goal` 的独立记录。顺序为一次
  ARM（1）、持续 DRIVE（2）、一次 STOP（3）。ARM 与 DRIVE 回显触发写入
  的采样周期，STOP 引用最近采样。ARM、STOP 的目标均为三项零值。
  普通工作台记录的 `station_target` 只描述目标，不证明主机已发送命令，
  不能据此补造 `op`。没有写入旁注时，可改用[轮式里程复核](odometry.md)。

## 读数与边界

工具只对停车请求前的连续有效 RUN 评分。首秒作为过渡，之后至少还要有
一秒稳态。根据 X 型名义几何计算 M1～M4 各自的目标，按 32 位回绕和
编码器方向取相邻计数差，用设备时间计算有符号均速。非零目标轮按以下
调参条件检查。

- 平均速度方向正确，单轮绝对偏差不超过 0.2 mm/s 与目标幅值的 3%
  中的较大值。活跃轮均速幅值的极差不超过 0.3 mm/s 与 3% 中的较大值。
- 每个起点取至少 250 ms 后的首个端点，沿目标方向的净进展必须为正。
  连续未超过此前最高位置的采样时长小于 250 ms。滚动窗口相互重叠，
  约 20 Hz 的反馈不能排除帧间停顿或短时反向。
- 斜向的两只零目标轮在全段均应无输出和计数变化。分别列出有符号净变化
  `net_counts`、离初始位置的最大绝对偏移 `peak_abs_counts`、相邻计数
  变化绝对值之和 `travel_counts` 及输出峰值 `peak_ticks`。短暂滚动后
  返回原位也会报告。单格抖动需结合波形复查，不能据此断定机械滑动。

`events_dropped` 逐组报告首末健康帧的 `initial`、`final` 和增量 `added`。
同一次启动的历史值不能跨方向相加。例如初末均为 89 表示已有 89 条事件丢失，
本组两个健康端点之间未观察到新增。计数下降会拒绝该记录。新增丢失或达到
计数饱和会令 `meets_goals` 为假。首条之前、末条之后的事件不在统计范围内。
末帧 IDLE 和零输出是软件反馈。实际轮位、地面运动方向、距离、转角及
物理停机能力仍需独立测量。
