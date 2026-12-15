"""Fixed scope, units and comparisons. No physical thresholds live here."""

STATIC = ("H01", "H02", "H03a")
POWERED = ("H03b", "H07", "H08", "H09")
WHEELS = ("M1", "M2", "M3", "M4")
BOTH = tuple(f"{wheel}_{step}" for wheel in WHEELS
             for step in ("forward", "reverse"))


def define(cases, references, retest, **metrics):
    # Each case also requires a measured upper bound on alignment error.
    criteria = {}
    for name, unit in dict(sync_error="us", **metrics).items():
        op = "le"
        if unit.startswith(">="):
            op, unit = "ge", unit[2:]
        if unit == "bool":
            op = "true"
        criteria[name] = {"unit": unit, "op": op}
    return dict(cases=cases, references=references.split(), retest=retest,
                criteria=criteria)


MATRIX = {
    "H01": define(
        ("power_on", "reset", "download", "boot"),
        "gpio3 gpio46 bridge current",
        "同步复测 GPIO3/46、全部桥端和电流，覆盖各阶段切换区间。",
        expected_levels="bool", unwanted_pulse="us", peak_current="mA"),
    "H02": define(
        WHEELS, "off_request bridge current",
        "对照关断请求标记，逐路复测桥端和电流达到规定状态的时刻。",
        expected_output="bool", expected_current="bool",
        output_delay="us", current_delay="us"),
    "H03a": define(
        ("static", "failure", "recovery"), "stop_chain bridge current",
        "独立核查停机链图纸、静态输出、失效状态和恢复前置条件。",
        independent="bool", safe_state="bool", restart_interlock="bool"),
    "H03b": define(
        ("stop", "fault"), "stop_trigger displacement clock",
        "静态三项复核后，在受限工况复测停机、位移与故障恢复。",
        stop_time="ms", stop_distance="mm", recovery_safe="bool"),
    "H04": define(
        BOTH, "wheel_position revolutions marker",
        "独立标记每个插座对应轮位，双向复测倍率和漏计数。",
        position_ok="bool", direction_ok="bool", counts_error="count/rev",
        lost_counts="count"),
    "H05": define(
        ("+x", "-x", "+y", "-y", "+z", "-z"),
        "attitude temperature clock",
        "固定温度、时窗与带宽，分姿态复测安装方向及静态统计。",
        axis_ok="bool", sign_ok="bool", accel_bias="m/s2",
        accel_noise="m/s2", accel_drift="m/s2", gyro_bias="rad/s",
        gyro_noise="rad/s", gyro_drift="rad/s"),
    "H06": define(
        ("multi_point", "historical_30cm"), "voltmeter echo distance",
        "复测多点电压及超声波形，单列约 30 cm 读到 75 mm 的历史异常。",
        divider_error="%", nonlinearity="mV", pulse_error="us",
        echo_peak="V", distance_error="mm", invalid_echoes="count"),
    "H07": define(
        BOTH, "speed resolution",
        "逐轮重复 T07，以独立测速和分辨率复算，保留 M2 未起转记录。",
        direction_ok="bool", response="ms", overshoot="%",
        repeatability="m/s"),
    "H08": define(
        BOTH, "speed_m1 speed_m2 speed_m3 speed_m4",
        "同一时基下对照四路外部转速和各自目标，复测双向同步。",
        direction_ok="bool", speed_error="m/s", skew="ms"),
    "H09": define(
        ("forward", "turn", "lateral"), "position continuous_yaw",
        "以独立定位复测 T08 三种动作，保留完整转角并复核时间对齐。",
        continuous_reference="bool"),
    "H10": define(
        ("normal", "stress", "fault", "adc_fault"), "clock trigger",
        "对齐外部时间标记与逐周期记录，复测压力及 ADC 异常路径。",
        max_period="us", jitter="us", missed="count", max_execution="us"),
    "H11": define(
        ("stress_baseline", "stress_diagnostics"), "bus clock",
        "同等压力下复测有无诊断时各任务栈、堆、总线占用及额外耗时。",
        control_stack=">=B", service_stack=">=B", diagnostics_stack=">=B",
        min_heap=">=B", largest_block=">=B", bus_load="%",
        diagnostic_cost="us"),
}
