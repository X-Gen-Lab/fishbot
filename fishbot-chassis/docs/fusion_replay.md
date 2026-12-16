# 轮式与 IMU 融合的离线核对

在 `fishbot-chassis` 下使用 Host 工具链和 Python 3.10 以上版本。
`E` 指向仓外证据目录，`B` 指向仓外 Host 构建目录。

```sh
cmake -S tests/host -B "$B" -G Ninja
cmake --build "$B" --target replay_estimate
ctest --test-dir "$B" -R '^control.fusion_replay$' --output-on-failure
python -B tests/acceptance/fusion_replay.py "$E/forward_left/wire.jsonl" \
    --engine "$B/control/replay_estimate" --imu "$E/imu-six.json" \
    --trace --out "$E/forward_left/fusion.json"
```

也可输入上位机的 `records.jsonl` 和静态候选 `imu-static.json`。
去掉 `--trace` 仅汇总，去掉 `--out` 打印到终端。拒绝覆盖文件。
沿用轮式里程工具的 FB1 校验，核对设备、版本、配置和候选轴向。
记录保留原始文件与标定报告的 SHA-256 以及 Host 构建版本。

首帧建立计数和时间基准。按相邻编码器端点的实测时间差调用两次
`fb_estimate_step`，用同一组计数增量和原生几何分别求轮式与融合位姿。
当前有效 IMU 若晚于端点，只保留到下一帧。下一帧有可用的当前读数时优先
用当前读数。发送时和积分时的数据年龄均须在 [0, 50) 毫秒内，生产算法
还检查时间递增、序号前进及角速度。无合格读数时按轮速推进融合位姿。

`wheel` 与 `fused` 位置以米表示，累计航向以度表示，跨整圈不归零。
`fused_intervals` 包含成功延后一帧的 `deferred_intervals`，
其余区间计入 `fallback_intervals`。日志约 20 Hz，不插值，无法复原
板上 100 Hz 的完整轨迹。悬空试转时轮子与机体的实际运动不同。
结果仅供离线比较，不写入设备，也不能替代独立的落地位姿基准。
