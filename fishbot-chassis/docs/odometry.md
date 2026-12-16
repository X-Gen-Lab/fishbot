# P2 轮式里程与独立位置参考

在 fishbot-chassis 下用 Python 3.12 运行。工具只读本地记录，既不连接串口，
也不改变配置。它按[名义 X 型麦轮几何](../config/calibration.json)计算四轮
位移。悬空时只能检查轮子所对应的运动量，无法测出落地距离或转向精度。

## 查看一次运动

从[工作台](station.md)导出的 records.jsonl 中选取一次完整录制。
开始、结束都应包含至少 100 ms 的 IDLE、四路输出为零且原始计数不变的样本。
一次录制只做一个动作，保留起步过渡与停车后的滑行。以下命令假定原件在仓外。

~~~bash
python -B tests/acceptance/odometry.py estimate ../../p2/forward-1/records.jsonl
~~~

输出的 x_m 沿起始前方为正，y_m 沿起始左方为正，yaw_deg 逆时针为正，
累计角度保留完整圈数。wheel_m 按 M1～M4 顺序给出已计入方向的米数。
每个采样区间只对原始计数做一次 32 位模差和方向修正，按中点航向积分。
角度和位移不使用请求速度、陀螺仪或上位机的融合结果。首末端点时间
start_us、end_us 均为本次启动的设备微秒时间。boot_id 用字符串保存，
不要让表格软件把该标识转成浮点数。

工具依据 FB1 载荷重算 CRC，核对身份、配置摘要、质量、有效性、
单调时间、控制周期及反馈速度上限。工作台可能在首个采样前补入先前的
身份和健康帧，此后所有 FB1 帧序号都须连续。相邻采样间隔上限采用
两个 50 ms 遥测周期加一个 10 ms 控制周期。中断、跨启动、坏帧或
不完整的静止端点均需重新采集。CRC 只能核对数据一致性。

## 生成 T08 测试清单

建立仓外目录后运行以下命令。模板不含任何测量值。

~~~bash
mkdir ../../p2
python -B tests/acceptance/odometry.py template > ../../p2/runs.csv
~~~

按 runs.csv 中的路径放入九组独立记录，每组有唯一的 capture_id，
一份 records.jsonl 和一份由外部定位原件提取的 reference.csv。
所有文件使用 UTF-8。清单使用相对路径，原件保存在清单所在目录或其子目录。
每组保留原始仪器输出与时间对齐依据，不能把电机请求值、轮速、
同源 IMU 或回放结果填作外部定位读数。

| mode | 正方向 | value 的单位 | 目标 | 次数 |
|---|---|---|---:|---:|
| forward | 起始前方 | m | 2 | 3 |
| lateral | 起始左方 | m | 1 | 3 |
| turn | 逆时针 | ° | 360 | 3 |

每份 reference.csv 使用如下表头。

~~~csv
capture_id,source,device_id,boot_id,mode,end_us,value
~~~

每行 source 填 external。capture_id 和 mode 与清单相同。device_id
和 boot_id 对应本次底盘的身份及启动号。先用独立同步依据把外部测量
对齐到设备时钟，end_us 按微秒严格递增，首末两行分别对应上一步的
start_us 和 end_us。value 填外部坐标或连续航向读数，工具计算终减始。
直行、横移至少需要两个端点。转向应使用仪器的连续累计角度，
相邻读数变化须小于 180°，不能只填首末两行 0°、360°，也不能将
末端折回 0°。缺少连续航向或不能确定圈数时不具备转角验证条件。

## 比对与留证

~~~bash
python -B tests/acceptance/odometry.py verify ../../p2/runs.csv --out ../../p2/r
python -B tests/acceptance/bench.py T08 ../../p2/r/T08.csv
python -B tests/acceptance/check_odometry.py
~~~

输出目录须是仓外新目录。T08.csv 保留[原始列名](../tests/acceptance/t08.csv)。
review.json 包含输入文件的 SHA-256、设备身份、各段估计和比较结果。
同批数据必须来自同一设备、版本和配置。重复编号、重复文件、同一次启动
的重叠区间和方向不符会被拒绝。

原[计算器](../tests/acceptance/bench.py)先检查外部参考的完成度，
前进、横移、转向允许的目标偏差依次为 0.1 m、0.1 m、10°。
轮式误差依次按相对 5%、相对 10% 和绝对 10° 比较。数据完整且误差
超限时仍输出结果，退出码为 1。输入无效时报告错误，不生成比较表。
最后一条命令使用合成数据，仅验证工具行为。

即使 t08_within_limits 为真，hardware_accepted 也始终为假。工具不能
独立证明外部来源、传感器安装和同步精度。整机验收还须按
[H09](hardware_acceptance.md)复核参考不确定度、试验条件与独立审核记录。
