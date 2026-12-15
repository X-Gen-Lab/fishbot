# FishBot 四驱 V2 板卡与执行边界

本固件通过[本机串口](station.md)请求闭环速度，标定未签收
（`commissioned=false`）。下文的接线来自
[上游 pinmap](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/boards/fishbot_4wd_v2/pinmap.json)
与[板图](hardware/fishbot-4wd-v2.jpg)。编译使用 [board.json](../config/board.json)。

![FishBot 4WD V2 接口方位](hardware/fishbot-4wd-v2.jpg)

图中 Type-C 在左、天线在右，顶部从左至右为 BAT、M4、M3、M2、M1。
六针座从左至右为 OUT1−、GND、E1、E2、3V3、OUT1+。IN1、IN2 位于
MCU 到驱动芯片之间，插座的 OUT 脚位于驱动芯片到电机之间。

| 物理插座 | IN1 / IN2 GPIO | E1 / E2 GPIO | 电机符号 | 编码器符号 | 逻辑轮位 |
|---|---|---|---|---|---|
| M1 | 4 / 5 | 6 / 7 | −1 | +1 | 待签收 |
| M2 | 15 / 16 | 17 / 18 | +1 | −1 | 待签收 |
| M3 | 8 / 3 | 20 / 19 | −1 | +1 | 待签收 |
| M4 | 46 / 9 | 10 / 11 | +1 | −1 | 待签收 |

方向基线可对照 [FishROS 接线顺序](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/src/fishbot.cpp#L164-L173)、
[PWM 库](https://github.com/fishros/Esp32McpwmMotor/blob/145c06da90599769419abd46d858f17b4f018929/Esp32McpwmMotor.cpp#L50-L79)
和[编码器库](https://github.com/fishros/Esp32PcntEncoder/blob/7cce8d01fa2d343878f3e70c71d95cb51a387316/Esp32PcntEncoder.cpp#L33-L86)。
Drive 只处理插座序号。方向符号记录在 [calibration.json](../config/calibration.json)，
随轮位映射交给控制算法，各应用一次。未签收时只能将原始观测归属到 M1–M4。

## 其他接口

| 资源 | 路由与边界 |
|---|---|
| MCU | ESP32-S3，240 MHz，4 MiB Flash。PCB 丝印 v2.0.0 和历史芯片修订 v0.2 分别记录 |
| 串口 | CH340 连接 UART0，TX43、RX44，115200 波特。左侧 Type-A 标作供电输出 |
| I²C | SDA12、SCL13，100 kHz。板载 IMU 历史识别为 0x6A 的 LSM6DS3TR-C 兼容设备，保留 MPU6050 探测。OLED 为 SSD1306 兼容 128×64，地址 0x3C |
| LED | GPIO48 已占用，扩展排针上的同一信号不能另用 |
| 电压 | GPIO14 接 ADC。分压换算系数暂取 5.02，仍需用独立仪表标定。无法据此判定电机电流、电量百分比或欠压阈值 |
| 超声 | Trigger21、Echo47，共用摄像头接口。回波电平兼容性未确认，不能作为独立防撞链路 |
| 保留 | GPIO0 留给 BOOT。CAN、摄像头和其他扩展引脚均未启用 |

### 启动风险

GPIO3 和 GPIO46 兼作绑带和驱动输入。上电、复位、下载模式和 Bootloader
阶段的电机输入电平均未验证。软件无法证明这些时段的 H 桥关断。
GPIO19、20 已分配给 M3 编码器。[Board](../components/board/board.c)
编译时要求 UART0 默认路由、无次控制台，拒绝使能原生 USB 串口。
本工程的最小编译闭包未引入 `esp_driver_usb_serial_jtag`，相应的
`CONFIG_USJ_ENABLE_USB_SERIAL_JTAG` 保持未定义，不在默认配置中写入该项。
[SDK 的 S3 启动逻辑](https://github.com/espressif/esp-idf/blob/051e4c4eb20346e043cdd47bc388fde75ff8af63/components/esp_system/port/soc/esp32s3/clk.c#L292-L300)
在对应配置下关闭 USB Serial/JTAG 焊盘和总线时钟，不能据此推断复位阶段波形。

### ADC 阻塞与看门狗边界

[电压采样](../components/sensing/battery.c)在 ADC 单元上电后读取
`SENS_SARDATE_REG` 的 `SENS_SAR_DATE` 字段。全零或全一时停用该测量。
这只能筛除寄存器缺失等明显异常，不能证明下一次转换会完成。

CPU0 的 Service 调用 [v6.1.1 的 adc_oneshot_read](https://github.com/espressif/esp-idf/blob/051e4c4eb20346e043cdd47bc388fde75ff8af63/components/esp_adc/adc_oneshot.c#L228-L261)
时，获取 ADC 锁失败可以返回 `ESP_ERR_TIMEOUT`。获得锁后，第 231 行进入
RTC 临界区，第 252 行调用转换函数。[HAL 第 150 行](https://github.com/espressif/esp-idf/blob/051e4c4eb20346e043cdd47bc388fde75ff8af63/components/esp_hal_ana_conv/adc_oneshot_hal.c#L146-L154)
轮询转换完成事件，没有内建超时。若事件一直缺失，CPU0 可能无法退出临界区，
传感器刷新、显示和诊断会停滞，不能保证按期返回错误。

[中断看门狗与任务看门狗](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/api-reference/system/wdts.html)
分别监督中断受阻和任务长期失活。具体配置见目标构建的 `sdkconfig`。
看门狗触发异常处理或复位不能为 ADC 调用给出耗时上界，也不能保证控制域的
10 ms 截止或 H 桥物理关断。实板仍需验证转换异常、系统复位与复位期间的电平。

## 所有权与失败处理

启动线程先验证所有路由互斥及 GPIO 输入输出能力，再逐一预装低电平并使能
八个驱动输入。一处失败也要尝试其余输入。Board 在移交前持有 I²C 总线、
四个 IMU 候选地址和一个 OLED 地址的设备句柄。地址句柄只表示已分配资源。
CPU0 的 Service 独占同步事务，读写按设备回执确定有效性。每次最多发送
32 字节、接收 16 字节，SDK 等待参数为 1–10 ms，应用层单次传输不重试。
I²C 或 LED 缺失时相应操作返回失败，控制域不执行总线 I/O。引脚标签中的
5V 只表明供电，信号电平、外部上拉和实际总线负载仍需独立测量。

[Drive](../components/drive/drive.c) 只接受一次板级插座所有权移交，
依次申请两个计时器和四套插座资源。每套含 PCNT Unit、两个 Channel、
MCPWM Operator、Comparator 和两个 Generator，共 30 个驱动句柄。
初始化阶段先逐个强制低电平，再统一复核全部输出、启动两组计时器并试读四路
计数。控制移交后，CPU1 是 Drive 的唯一调用者。

启动失败时先尝试全部关断，再按逆序停止并清理。停表命令在计数归零时生效，
回收时每个运行中的计时器等待两个 PWM 周期（2000 µs），正常关断不等待停表。
删除 Generator 后立即恢复 GPIO 低电平输出。
清理失败时保留未释放句柄、必要状态和插座所有权，阻止重复初始化。只有
Drive 成功归还插座且 CPU0 未接管设备时，启动线程才能释放 Board。

### PWM 与关断证据

M1/M2 和 M3/M4 各共用一个 MCPWM 计时器。按[上游独立 Mobile 固件](migration.md)
配置 500 kHz 计数时钟，向上计数，每周期 500 格，载波 1 kHz。
比较值取 `floor(abs(duty) * 500)`，在计数归零时装载。
零值双路强制低电平。非零请求先压低另一侧，写比较值，再解除目标侧持续强制。
计数器遍历 0 至 499，比较值为 500 时整周期保持高电平。
控制器与底层接口均以 100% 为幅值上限，对应 500 格。
数值边界只能说明可表示的请求范围，实物输出和持续负载能力仍需外部测量。
禁止直接切换方向。静止时间和换向许可由 Control 判定。

普通写入 `fb_drive_write` 按 [observe.c](../components/drive/observe.c)
仅接受零值。本机 RUN 的 `fb_drive_commit` 另行检查[代次与截止](../components/drive/permit.c)，
拒绝过期、已关断的旧代次或越界请求。工作台没有直接 PWM 写入接口。
窗口内各路提交逐一生效，发生失败立即中止并尝试全部关断。关断失败会锁存
物理插座位和饱和计数，成功重试不清除历史。`fb_drive_faults()` 将 Board
开机及清理阶段的 GPIO 失败与 Drive 记录按插座位合并，计数相加并饱和至
`UINT32_MAX`。一次全关失败只计一次，保留全部失败位。写入时对侧强制拉低
失败同时记入写入和关断历史。随后全关若再失败，另计一次。
快照中的 `applied_ticks` 只表明 SDK 确认的最近一次比较请求或关断结果，
无法证明更新已到达引脚。
实际换向波形、H 桥状态、停车距离和电流均未验证。

### 正交计数及回绕

每口按 E1、E2 原始顺序记录 AB 两相的双边沿，一个完整正交周期对应四个计数。
名义每轮转 1980 计数已包含双相双边沿，换算距离时不再乘四。见[刻度依据](control.md)。
滤波阈值为 1000 ns，上下限为 ±30000，两个限值都注册为监视点。
[v6.1.1 的 PCNT 实现](https://github.com/espressif/esp-idf/blob/051e4c4eb20346e043cdd47bc388fde75ff8af63/components/esp_driver_pcnt/src/pulse_cnt.c)
中，中断服务累加及读取补偿都用有符号 `int`。为保证长时间运行时的行为，
仅对 `esp_driver_pcnt` 增加 GCC `-fwrapv`，并断言 32 位宽度。
Drive 将结果按 C99 规则转换到模 2³² 的无符号计数，单路读取失败只清除该路
有效位。Control 在扩展精度中解算模差，拒绝半圈歧义、越界速度、采样
超时及任何关键反馈缺失。中断滞留、硬件多次越限和真实滤波效果仍需实测。

## 验证与历史未决项

[Mock 用例](../tests/mocks/drive/mock_drive.c) 校验实际引脚、申请和释放顺序、
部分写入失败、首轮全关失败与重试、采样有效位和量化边界。
[产品驱动测试](../tests/mocks/drive/mock_observe.c) 分别检查直接写入限制、
许可代次和截止边界。[判定器负例](../tests/mocks/drive/negative.py)
只改测试构建目录中的临时副本。放开直接写入、接受过期许可或让全关在
首次失败时提前返回均须触发预期断言。

以下均为[上游历史观测](https://github.com/X-Gen-Lab/xplat-fishbot/blob/71c2148ec2cdcb059846a2f64bdff229a43ab7e3/docs/verification.md#L71-L78)，本版本未实测。

- M2 曾出现 GPIO15 有边沿、四路计数增量为零、目视未起转。
  2026-12-13 的独立悬空复验中四路依次转动，M2 未复现旧症状。
  驱动输出、电流、接插件与负载均缺少独立证据，根因未定。
- 历史手转记录缺少独立事件标记。插座轮位、方向、机械倍率、几何参数、
  IMU 轴向及零偏均待签收。
- 距挡板约 30 cm 时，最后 12 次测量均为 75 mm。保留原始偏差，未增加
  单点修正倍率。探头、测量起点、反射、原始脉宽与外部参考仍待核验。
