"use strict";

// Every string from the archive is inserted as text, never as markup.
const $ = id => document.getElementById(id);
const payload = JSON.parse($("data").textContent);
const colors = ["#62ecd3", "#ffb973", "#88b7ff", "#ed94c8", "#eef7a8"];
const sourceNames = {
    encoder: "编码器", imu: "IMU", battery: "电池",
    sonar: "超声", timing: "控制时序", health: "设备累计与资源"
};
const motors = suffix => [1, 2, 3, 4].map(n => "m" + n + "_" + suffix);
const axes = prefix => ["x", "y", "z"].map(k => prefix + "_" + k);
const signals = {
    encoder: [
        ["原始计数", "count", motors("count")],
        ["相邻有效端点模差", "count", motors("delta")],
        ["名义轮速", "m/s", motors("mps")]
    ],
    imu: [
        ["加速度", "m/s²", axes("accel_mps2")],
        ["角速度", "rad/s", axes("gyro_radps")],
        ["加速度原码", "LSB", axes("accel_raw")],
        ["角速度原码", "LSB", axes("gyro_raw")]
    ],
    battery: [
        ["分压换算与滤波", "V", ["unfiltered_v", "voltage_v"]],
        ["引脚电压", "mV", ["pin_mv"]],
        ["ADC 原码", "count", ["adc_raw"]],
        ["换算电压减外部参考", "V", ["residual_v"]]
    ],
    sonar: [
        ["距离", "m", ["range_m"]],
        ["原始回波", "µs", ["echo_us"]],
        ["距离减外部参考", "m", ["residual_m"]]
    ],
    timing: [
        ["发布检查减计划释放", "µs", ["total_us"]],
        ["事务阶段", "µs", ["wake_us", "span_us", "commit_us"]],
        ["抽样间隔偏离 50 ms", "µs", ["jitter_us"]]
    ],
    health: [
        ["累计峰值与分位上界", "µs",
         ["worst_us", "p50_us", "p95_us", "p99_us"]],
        ["各阶段累计峰值", "µs",
         ["wake_us", "span_us", "compute_us", "commit_peak_us", "copy_us"]],
        ["时序与丢弃", "次",
         ["missed", "overrun", "samples_dropped", "events_dropped"]],
        ["关断失败", "次", ["off_failures", "driver_off_failures"]],
        ["任务栈水位", "B", ["stack", "service_stack", "diag_stack"]],
        ["内部堆", "B", ["heap_min", "largest"]]
    ]
};
const description = {
    encoder: "只对相邻有效端点求模差。净增量为零不能证明停止。",
    imu: "满量程为 ±2 g 与 ±250 °/s。窗口是否静止须另行确认。",
    battery: "采用板级参考分压比。超范围原始证据保留在 battery.csv。",
    sonar: "超范围单脉宽保留在 sonar.csv。回波状态与距离有效性独立显示。",
    timing: "采样间隔是诊断端点间隔。提交与发布可能包含同一次关断重试。",
    health: "按发送时刻显示累计统计。栈水位为零也可能意味着任务未创建。"
};
const eventNames = ["", "关断失败", "软件恢复", "控制状态", "IMU",
                    "超声", "电池", "LED"];
let summary, tables, source, records, cursor, plots, zoom, frame;

function element(name, text, css) {
    const node = document.createElement(name);
    if (text != null) node.textContent = text;
    if (css) node.className = css;
    return node;
}
function fmt(n) {
    if (!Number.isFinite(n)) return "—";
    if (Number.isInteger(n)) return String(n);
    return String(Number(n.toPrecision(6)));
}
function time(record) {
    return record.source_us || record.tx_us || 0;
}
function unroll(table) {
    const [fields, ...values] = table;
    return values.map(row => Object.fromEntries(
        fields.map((key, i) => [key, row[i]])));
}
function table(id, labels, values) {
    const view = element("table");
    const heading = view.createTHead().insertRow();
    labels.forEach(label => heading.append(element("th", label)));
    const body = view.createTBody();
    for (const row of values) {
        const tr = body.insertRow();
        row.forEach(value => tr.insertCell().append(value ?? "—"));
    }
    $(id).replaceChildren(values.length ? view :
        element("p", "当前段没有对应记录", "muted"));
}
function stat(label, value, unit, warn) {
    const box = element("div");
    box.append(element("small", label),
               element("span", fmt(value), warn ? "number warn" : "number"),
               element("small", unit));
    $("stats").append(box);
}
function overview() {
    const info = summary.identity;
    const hw = summary.device;
    const seen = summary.timing.total_us;
    $("identity").replaceChildren(
        element("span", [info.board, info.fw, info.sdk, info.git?.slice(0, 10)]
            .filter(Boolean).join("  /  ") || "未收到版本信息"),
        element("span", "来源标记 " + payload.origin),
        element("span", "设备 " + (info.device_id || "未知")));
    $("stats").replaceChildren();
    stat("有效控制样本", seen.valid, "条 · 共 " + seen.total + " 条");
    stat("有效采样率", seen.rate_hz, "Hz · 诊断抽样");
    stat("设备 P99", hw.p99_us, "µs · 累计上界");
    stat("设备最大耗时", hw.worst_us, "µs · 累计");
    stat("控制漏周期", hw.missed, "次 · 累计", hw.missed);
    stat("帧号缺口", summary.format === "FB1" ? summary.frame_gaps : null,
         "帧 · 本段", summary.frame_gaps);
    const notes = [];
    if (!info.device_id) notes.push("设备身份未知");
    if (["sil", "mock", "qemu", "synthetic"].includes(payload.origin)) {
        notes.push("模拟或合成数据");
    }
    if (summary.format !== "FB1") notes.push("文本记录无逐周期原始量");
    if (info.config && info.config !== payload.nominal.config) {
        notes.push("设备配置与本地名义刻度不一致");
    }
    if (summary.errors) notes.push("解码异常 " + summary.errors + " 条");
    if (hw.events_dropped) notes.push("累计事件丢弃 " + hw.events_dropped);
    if (hw.samples_dropped) notes.push("累计采样丢弃 " + hw.samples_dropped);
    for (const gap of summary.event_gaps) {
        notes.push("事件号缺口 " + gap.join("–"));
    }
    if (summary.first_fault) {
        notes.push("首故障周期 " + summary.first_fault.first_cycle);
    }
    $("notice").textContent = notes.join("  ·  ");
}
function stats() {
    if (source === "health") {
        table("metrics", ["设备最近累计值", "数值"], signals.health
            .flatMap(group => group[2])
            .map(key => [key, fmt(summary.device[key])]));
        return;
    }
    const values = Object.entries(summary[source])
        .filter(([, s]) => s && typeof s.valid === "number")
        .map(([k, s]) => [k, s.valid + " / " + s.total, ...[
            s.rate_hz, s.min, s.mean, s.max, s.stddev, s.drift_per_s,
            s.p50, s.p95, s.p99].map(fmt),
            Object.entries(s.missing).map(v => v.join(" × ")).join("  ")]);
    table("metrics", ["信号", "有效 / 总数", "Hz", "最小", "均值", "最大",
          "标准差", "漂移 / 秒", "P50", "P95", "P99", "缺失原因"], values);
}
function events() {
    const values = unroll(tables.faults)
        .sort((a, b) => a.at_us - b.at_us)
        .map(e => {
            const button = element("button", fmt(e.at_us));
            button.onclick = () => jump(e.at_us);
            const name = e.type === "first" ? "首故障" :
                e.type === "state" ? "控制快照" : eventNames[e.source];
            const detail = e.type === "event"
                ? ["event_seq", "phase", "mask", "status", "error",
                   "related_seq", "related_us", "echo_reason"]
                : e.type === "first"
                    ? ["first_reason", "first_valid", "first_counts"]
                    : ["state", "reason", "write_mask", "fault_write_mask",
                       "off_failed_mask", "write_failed_mask", "disabled"];
            return [button, name, fmt(e.cycle ?? e.first_cycle), fmt(e.offset),
                    e.quality || "—", detail.filter(k => e[k] != null)
                        .map(k => k + "=" + e[k]).join("  ")];
        });
    $("eventCount").textContent = values.length + " 条 · 点击时间定位";
    table("events", ["时间 µs", "来源", "周期", "字节偏移", "质量", "明细"],
          values);
}
function nearest(t) {
    let a = 0, b = records.length - 1;
    while (a < b) {
        const j = (a + b) >> 1;
        if (time(records[j]) < t) a = j + 1;
        else b = j;
    }
    if (a && t - time(records[a - 1]) < time(records[a]) - t) return a - 1;
    return a;
}
function jump(t) {
    if (!records.length) return;
    zoom = 2000000;
    move(nearest(t));
    $("nav").scrollIntoView({block: "start"});
}
function plot([title, unit, keys]) {
    const card = element("section", null, "plot");
    const titleBar = element("div", null, "trace");
    const legend = element("div", null, "row");
    titleBar.append(element("h3", title + " · " + unit), legend);
    const canvas = element("canvas");
    canvas.setAttribute("aria-label", title + " " + unit);
    const visible = keys.map(() => true);
    const buttons = keys.map((key, i) => {
        const button = element("button", key, "legend");
        button.style.setProperty("--series", colors[i]);
        button.setAttribute("aria-pressed", "true");
        button.onclick = () => {
            visible[i] = !visible[i];
            button.setAttribute("aria-pressed", visible[i]);
            draw();
        };
        legend.append(button);
        return button;
    });
    card.append(titleBar, canvas);
    $("charts").append(card);
    let hit;
    canvas.onpointerdown = event => {
        if (hit) move(hit(event.offsetX));
    };
    canvas.onpointermove = event => {
        if (hit && !frame && !zoom && event.pointerType === "mouse") {
            move(hit(event.offsetX));
        }
    };
    return function render(left, right, lo, hi) {
        const ctx = canvas.getContext("2d");
        const w = canvas.clientWidth, h = canvas.clientHeight;
        const ratio = window.devicePixelRatio || 1;
        canvas.width = w * ratio;
        canvas.height = h * ratio;
        ctx.scale(ratio, ratio);
        ctx.font = '11px Consolas, monospace';
        const x0 = 76, x1 = w - 12, y0 = 13, y1 = h - 28;
        const x = t => x0 + (x1 - x0) * ((t - left) / (right - left));
        hit = x => nearest(left + (right - left) * (x - x0) / (x1 - x0));
        const stroke = (x0, y0, x1, y1, color) => {
            ctx.strokeStyle = color;
            ctx.beginPath();
            ctx.moveTo(x0, y0);
            ctx.lineTo(x1, y1);
            ctx.stroke();
        };
        let low = Infinity, high = -Infinity;
        keys.forEach((key, i) => {
            buttons[i].textContent = key + " " + fmt(records[cursor][key]);
            if (!visible[i]) return;
            for (let k = lo; k <= hi; k++) {
                const v = records[k][key];
                if (!Number.isFinite(v)) continue;
                low = Math.min(low, v);
                high = Math.max(high, v);
            }
        });
        const empty = !Number.isFinite(low);
        if (empty) low = high = 0;
        const padding = (high - low) * 0.12 || 1;
        low -= padding;
        high += padding;
        const y = v => y1 - (y1 - y0) * (v - low) / (high - low);
        const stops = Math.max(1, Math.floor((x1 - x0) / 96));
        ctx.fillStyle = "#99b4be";
        for (let i = 0; i <= stops; i++) {
            const t = left + (right - left) * i / stops;
            stroke(x(t), y0, x(t), y1, "#20343c");
            ctx.textAlign = i === stops ? "right" : i ? "center" : "left";
            ctx.fillText((t / 1e6).toFixed(3) + " s", x(t), h - 8);
        }
        ctx.textAlign = "right";
        for (let i = 0; i <= 4; i++) {
            const v = low + (high - low) * i / 4;
            stroke(x0, y(v), x1, y(v), "#253c45");
            if (!empty) ctx.fillText(fmt(v), x0 - 9, y(v) + 3, x0 - 11);
        }
        for (let k = lo; k <= hi; k++) {
            const r = records[k];
            if (r.gap || r.quality && !r.quality.includes("no_baseline")) {
                const pos = x(time(r));
                stroke(pos, y0, pos, y1, "#ff777a60");
            }
        }
        if (empty) {
            ctx.textAlign = "center";
            ctx.fillText("窗口内无可见测量", (x0 + x1) / 2, (y0 + y1) / 2);
        }
        keys.forEach((key, i) => {
            if (!visible[i]) return;
            ctx.strokeStyle = colors[i];
            ctx.fillStyle = colors[i];
            ctx.lineWidth = 1.4;
            ctx.beginPath();
            let connect = false;
            for (let k = lo; k <= hi; k++) {
                const r = records[k], value = r[key];
                if (!Number.isFinite(value)) {
                    connect = false;
                    continue;
                }
                const a = x(time(r)), b = y(value);
                if (!connect || r.gap) {
                    ctx.moveTo(a, b);
                    ctx.fillRect(a - 1, b - 1, 2, 2);
                } else ctx.lineTo(a, b);
                connect = true;
            }
            ctx.stroke();
            const r = records[cursor];
            if (Number.isFinite(r[key])) {
                ctx.beginPath();
                ctx.arc(x(time(r)), y(r[key]), 4, 0, Math.PI * 2);
                ctx.fill();
            }
        });
        const now = x(time(records[cursor]));
        stroke(now, y0, now, y1, "#e0ecefaa");
    };
}
function draw() {
    const r = records?.[cursor];
    if (!r) return;
    $("counter").textContent = (cursor + 1) + " / " + records.length;
    $("seek").value = cursor;
    const detail = [
        "时间 " + fmt(time(r)) + " µs",
        "序号 " + fmt(r.source_seq),
        "偏移 " + r.offset + " · " + r.length + " B"
    ];
    if (r.age_us != null) detail.push("年龄 " + r.age_us + " µs");
    if (r.raw_valid != null) detail.push("原码掩码 0x" + r.raw_valid.toString(16));
    if (r.echo_reason != null) detail.push("回波码 " + r.echo_reason);
    $("position").textContent = detail.join("   /   ");
    const codes = r.quality.split("|").filter(c => !c.endsWith(":no_baseline"));
    $("quality").textContent = codes.join(" · ") ||
        (r.quality ? "首个有效端点，尚无前序基线" : "");
    let lo = 0, hi = records.length - 1;
    let left = time(records[0]), right = time(records[hi]);
    if (zoom && right - left > zoom) {
        left = Math.max(left, Math.min(right - zoom, time(r) - zoom / 2));
        right = left + zoom;
        lo = nearest(left);
        hi = nearest(right);
        if (time(records[lo]) < left) lo++;
        if (time(records[hi]) > right) hi--;
    }
    if (left === right) {
        left -= 50000;
        right += 50000;
    }
    plots.forEach(render => render(left, right, lo, hi));
}
function pause() {
    cancelAnimationFrame(frame);
    frame = null;
    $("play").textContent = "播放";
}
function move(index) {
    pause();
    cursor = Math.max(0, Math.min(records.length - 1, index));
    draw();
}
function play() {
    if (frame) return pause();
    if (records.length < 2) return;
    if (cursor === records.length - 1) move(0);
    $("play").textContent = "暂停";
    const t = performance.now();
    const begin = time(records[cursor]);
    const speed = Number($("speed").value);
    function advance(clock) {
        const target = begin + (clock - t) * 1000 * speed;
        const previous = cursor;
        while (cursor + 1 < records.length &&
               time(records[cursor + 1]) <= target) cursor++;
        if (previous !== cursor) draw();
        if (cursor + 1 === records.length) pause();
        else frame = requestAnimationFrame(advance);
    }
    frame = requestAnimationFrame(advance);
}
function choose(key) {
    pause();
    source = key;
    $("charts").replaceChildren();
    for (const node of $("nav").children) {
        node.setAttribute("aria-pressed", node.dataset.key === key);
    }
    records = unroll(tables[key]).sort((a, b) => time(a) - time(b));
    cursor = zoom = 0;
    const empty = records.length === 0;
    $("seek").max = Math.max(0, records.length - 1);
    for (const control of ["seek", "play", "zoom", "all", "back", "next"]) {
        $(control).disabled = empty;
    }
    $("first").disabled = empty || !summary.first_fault;
    $("note").textContent = description[key];
    if (key === "sonar") {
        $("note").textContent += " 无回波 " + summary.sonar.no_echo + " 条。";
    }
    stats();
    if (empty) {
        $("charts").append(element("p", "当前段没有这类记录", "empty"));
        for (const name of ["counter", "quality", "position"]) {
            $(name).textContent = "";
        }
    } else {
        plots = signals[key].filter(([, , keys]) =>
            !keys[0].startsWith("residual_") ||
            records.some(r => r[keys[0]] != null)).map(plot);
        draw();
    }
}
function selectSegment() {
    summary = payload.summaries[$("segment").value];
    tables = payload.segments[$("segment").value];
    overview();
    events();
    choose(tables.encoder.length > 1 ? "encoder" : "health");
}
if (!payload.segments.length) {
    $("segment").disabled = true;
    document.querySelector("main").replaceChildren(
        element("p", "所选窗口没有记录。请检查分段与设备时间范围。", "empty"));
} else {
    for (const [i, s] of payload.summaries.entries()) {
        const option = element("option", "段 " + s.segment + " · " + s.format);
        option.value = i;
        $("segment").append(option);
    }
    const active = payload.segments.findIndex(t => t.encoder.length > 1);
    if (active >= 0) $("segment").value = active;
    $("segment").onchange = selectSegment;
    for (const [key, label] of Object.entries(sourceNames)) {
        const button = element("button", label);
        button.onclick = () => choose(key);
        button.dataset.key = key;
        $("nav").append(button);
    }
    $("back").onclick = () => move(cursor - 1);
    $("next").onclick = () => move(cursor + 1);
    $("seek").oninput = e => move(Number(e.target.value));
    $("play").onclick = play;
    $("first").onclick = () => jump(summary.first_fault.first_done);
    $("speed").onchange = pause;
    $("zoom").onclick = () => {
        pause();
        const range = time(records.at(-1)) - time(records[0]);
        zoom = Math.max(100000, (zoom || range) / 2);
        draw();
    };
    $("all").onclick = () => { zoom = 0; draw(); };
    window.addEventListener("resize", draw);
    window.addEventListener("keydown", e => {
        if (e.target.matches("input, select") || !records.length) return;
        if (e.key === "ArrowRight") move(cursor + 1);
        if (e.key === "ArrowLeft") move(cursor - 1);
    });
    selectSegment();
}
