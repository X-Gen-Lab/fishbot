"use strict";

(() => {
    const $ = id => document.getElementById(id);
    const text = (id, value) => { $(id).textContent = value ?? "—"; };
    const fmt = (v, n = 2, unit = "") =>
        Number.isFinite(v) ? v.toFixed(n) + unit : "—";
    const states = ["BOOT", "IDLE", "ARMED", "RUN", "STOP", "FAULT"];
    const reasons = ["正常", "已撤销", "连接中断", "指令过期", "指令异常",
        "配置异常", "时序异常", "反馈异常", "无同向计数进展", "紧急停车", "输出写入失败",
        "关断失败", "停车超时", "计算异常"];
    const wheels = ["M1", "M2", "M3", "M4"];
    const axes = ["X", "Y", "Z"];
    const traces = ["#66efc4", "#ffb46f", "#8eb7ff", "#f596c8"];
    const colors = ["#018268", "#d9670c", "#3f73ca", "#b74583"];
    const local = location.protocol === "http:" && location.hostname === "127.0.0.1";
    const motions = [...document.querySelectorAll("[data-motion]")];
    const now = () => performance.now();
    const empty = () => ({ connected: false, ports: [], ready: false });
    let device = empty();
    let lastSampleAt = -Infinity;
    let lastSeq;
    let replay = false;
    let busy = false;
    let hold = null;
    let stopping = false;
    let resetting = false;
    let blockedEpoch = null;
    let networkError = "";
    let warning = "";
    let frames = [];
    let index = -1;
    let playback = null;
    let cursorX = null;
    let muted = new Set();
    let calibration = null;
    let manualProfile = false;

    function showNotice() {
        const duplicate = device.sample?.reason === 8 && device.sample.state === 5 &&
            device.error === "未检测到预期编码器进展，已撤销速度请求";
        const message = warning || (!replay && (networkError || (!duplicate && device.error)));
        $("notice").hidden = !message;
        text("notice", message || "");
    }

    function warn(message) {
        warning = message;
        showNotice();
    }

    function validArray(values, count) {
        return Array.isArray(values) && values.length === count &&
            values.every(Number.isFinite);
    }

    // Match the validity bits and age limits used by telemetry/analysis.py.
    function recent(s, time, maxAge) {
        return Number.isFinite(time) && time > 0 && s.tx_us >= time &&
            s.tx_us - time < maxAge;
    }

    function fresh(s) {
        return s?.fresh === true && recent(s, s.sample_us, 150000) &&
            s.end > 0 && s.end <= s.sample_us;
    }

    function countsValid(s) {
        return fresh(s) && s.raw_valid === 15 &&
            validArray(s.raw_counts, 4) && s.raw_counts.every(
                v => Number.isInteger(v) && v >= 0 && v < 4294967296);
    }

    function feedback(s) {
        return countsValid(s) && s.valid === 15 && s.odom_valid === true &&
            validArray(s.measured, 4);
    }

    // Never bridge a reboot, signal gap, invalid endpoint or ambiguous counter.
    // X geometry is nominal and signed only once, on raw socket increments.
    function sampleFrame(s, prev, identity, health, target, discontinuity = false) {
        const ticks = fresh(s) && validArray(s.applied_ticks, 4) ?
            s.applied_ticks : [];
        const imu = s.imu_status === 0 && (s.sensor_valid & 1) &&
            recent(s, s.imu_us, 50000);
        const f = {
            s, identity, health, target, t: 0, segment: prev?.segment || 0,
            speed: feedback(s) ? s.measured.map(v => v * 1000) : [],
            duty: ticks.map(v => Math.abs(v) <= 500 ? v / 5 : null),
            voltage: s.battery_status === 0 && (s.sensor_valid & 16) &&
                recent(s, s.battery_us, 500000) ? s.voltage_v : null,
            sonar: s.sonar_status === 0 && (s.sensor_valid & 8) &&
                recent(s, s.sonar_us, 250000) && Number.isFinite(s.range_m) ?
                s.range_m * 1000 : null,
            gyro: imu && validArray(s.gyro, 3) ? s.gyro : [],
            accel: imu && validArray(s.accel, 3) ? s.accel : [],
            elapsed: fresh(s) && s.release > 0 && s.sample_us >= s.release ?
                s.sample_us - s.release : null,
            delta: [], pos: null, gap: true, heading: []
        };
        const old = prev?.s;
        const dt = old ? s.end - old.end : 0;
        const joined = old && s.boot_id === old.boot_id &&
            s.segment === old.segment && s.cycle > old.cycle && dt > 0;
        if (old) {
            f.t = prev.t + (joined ? dt / 1e6 : .05);
            f.gap = discontinuity || !joined || dt > 110000 || !!s.frame_gap ||
                (identity && prev.identity && (identity.config !== prev.identity.config ||
                    identity.git !== prev.identity.git ||
                    identity.device_id !== prev.identity.device_id)) ||
                !!s.quality?.length || !!prev.s.quality?.length;
        }
        if (!feedback(s)) return f;
        f.pos = [0, 0, 0];
        if (old && !f.gap && prev.pos) {
            const dc = s.raw_counts.map((n, i) => (n - old.raw_counts[i]) | 0);
            if (dc.some(n => n === -2147483648 || Math.abs(n) * 76.159 > 1.5 * dt)) {
                f.gap = true;
            } else f.delta = dc;
        } else f.gap = true;
        if (old && f.gap) ++f.segment;
        FishBotPosition.advance(f, prev, calibration);
        return f;
    }

    function reason(n) {
        return Number.isInteger(n) ? reasons[n] ?? "原因码 " + n : "—";
    }

    // Telemetry and file contents always enter via textContent.
    const rows = wheels.map((wheel, i) => {
        const row = $("wheelRows").insertRow();
        row.style.setProperty("--wheel", colors[i]);
        row.insertCell().textContent = wheel;
        return Array.from({length: 5}, () => row.insertCell());
    });
    for (const channel of ["accel", "gyro"]) {
        for (const axis of axes) {
            const parent = document.createElement("div");
            parent.textContent = axis;
            const value = document.createElement("b");
            value.id = channel + axis;
            parent.append(value);
            $(channel).append(parent);
        }
    }

    function drawValues(f) {
        const s = f?.s || {};
        const h = f?.health || {};
        const id = f?.identity || (!replay && device.identity) || {};
        const valid = feedback(s);
        const goal = replay ? f?.target : device.target;
        const haveGoal = validArray(goal, 3) && (replay || device.connected);
        ["vx", "vy", "wz"].forEach((k, i) => text(k, haveGoal ? goal[i] : null));
        text("request", haveGoal ? (replay ? "已记录" : "主机目标") : "未记录");
        text("bootId", s.boot_id);
        text("stamp", fmt(s.end, 0, " µs"));
        for (const button of motions) {
            button.classList.toggle("recorded", replay && haveGoal &&
                matchesDirection(direction[button.dataset.motion], goal));
        }
        text("state", states[s.state]);
        $("state").className = "tag mono" + (s.state === 5 ? " warn" :
            s.state === 3 ? " on" : "");
        text("cycle", "周期 " + (s.cycle ?? "—"));
        text("mode", id.mode === 1 ? "串口控制" : id.mode === 0 ? "只读观察" : null);
        text("output", !f ? null : !fresh(s) ? "反馈过期" :
            s.off_failed || s.off_failed_mask ? "关断异常" :
            s.disabled ? "软件零输出" : s.permitted ? "已获许可" : "无许可");
        text("device", id.board ? id.board + " · " + String(id.device_id || "—").slice(0, 8) : null);
        text("firmware", id.fw);
        text("git", String(id.git || "—").slice(0, 8));
        text("config", String(id.config || "—").slice(0, 10));
        text("battery", fmt(f?.voltage, 3, " V"));
        text("sonar", s.sonar_status === 3 ? "无回波" : fmt(f?.sonar, 0, " mm"));
        text("posX", fmt(f?.pos?.[0], 2));
        text("posY", fmt(f?.pos?.[1], 2));
        text("yaw", fmt(f?.pos?.[2] * 180 / Math.PI, 2));
        text("odomInfo", !f ? "仅根据连续有效计数推算" : !f.pos ? "缺少有效计数" :
            f.segment ? "分段 " + (f.segment + 1) + " · 中断后归零" : "插座顺序推算 · 未校准");
        const nav = f?.nav;
        text("fusionMode", f?.mismatch ? "设备或配置不匹配" : !calibration ? "未载入候选" :
            !nav ? "等待有效反馈" : nav.used ? "PC 融合 · 候选" : f.gap ? "新段起点" : "本帧仅轮速");
        $("fusionMode").className = nav?.used ? "active" : f?.mismatch ? "warn" : "";
        text("fusionX", fmt(nav?.p[0], 2));
        text("fusionY", fmt(nav?.p[1], 2));
        text("fusionYaw", fmt(f?.heading[1], 2));
        const source = calibration?.mode !== "six" ? "静置候选 " :
            calibration.upright ? "六面轴向 · 静置零偏 " : "六面候选 ";
        text("imuAxis", calibration ? source + calibration.up.toUpperCase() : "未载入");
        text("imuBias", !calibration ? "只使用轮计数" :
            "零偏 " + fmt(calibration.bias * calibration.sign * 1000, 3, " mrad/s"));
        text("imu", ["未识别", "MPU6050", "LSM6DS3TR-C"][s.imu_kind] ?? "IMU");
        for (const channel of ["accel", "gyro"]) {
            axes.forEach((a, i) => text(channel + a, fmt(f?.[channel]?.[i], 3)));
        }
        text("period", id.period_us ? "标称 " + fmt(id.period_us / 1000, 1, " ms") : null);
        text("elapsed", fmt(f?.elapsed, 0, " µs"));
        text("worst", fmt(h.worst_us, 0, " µs"));
        text("p99", h.observations && h.p99_us !== 4294967295 ?
            fmt(h.p99_us, 0, " µs") : null);
        text("missed", h.missed);
        text("dropped", h.samples_dropped);
        text("eventDrops", h.events_dropped);
        $("eventDrops").className = h.events_dropped ? "warn" : "";
        text("heap", fmt(h.heap_min / 1024, 1, " KiB"));
        text("reason", reason(s.reason));
        text("first", h.first_fault ? reason(h.first_reason) + " #" + h.first_cycle :
            h.first_fault === 0 || h.first_fault === false ? "无" : null);
        text("offFailed", h.off_failures == null ? null :
            "控制 " + h.off_failures + " / 驱动 " + (h.driver_off_failures ?? "—"));
        text("failed", s.failed_wheel ? wheels[s.failed_wheel - 1] : null);
        text("faultCount", h.faults == null ? null : h.faults + " 次");
        $("faultCount").className = "tag" + (h.faults || s.state === 5 ? " warn" : "");
        rows.forEach(([raw, delta, dir, v, duty], i) => {
            const have = fresh(s) && (s.raw_valid & (1 << i)) &&
                Number.isInteger(s.raw_counts?.[i]);
            raw.textContent = have ? s.raw_counts[i] : "—";
            delta.textContent = f?.delta[i] ?? "—";
            const speed = f?.speed[i];
            v.textContent = fmt(speed);
            dir.textContent = !valid ? "—" : speed > 0 ? "正向" : speed < 0 ? "反向" : "零速";
            dir.className = speed > 0 ? "positive" : speed < 0 ? "negative" : "";
            duty.textContent = fmt(f?.duty[i], 1);
            duty.title = Number.isFinite(f?.duty[i]) ?
                s.applied_ticks[i] + " / 500" : "";
            $("pin" + i).setAttribute("fill", !f ? "#92a8a5" :
                have && valid ? colors[i] : "#be2e20");
        });
    }

    const fields = {
        speed: [wheels, "mm/s", 2], duty: [wheels, "%", 1],
        delta: [wheels, "计数", 0], voltage: [["电压"], "V", 3],
        gyro: [axes, "rad/s", 3], accel: [axes, "m/s²", 3],
        heading: [["轮式", "PC 融合"], "°", 2],
        elapsed: [["周期耗时"], "µs", 0], sonar: [["距离"], "mm", 0]
    };
    const chart = $("chart");

    function legend() {
        const [labels, unit] = fields[$("metric").value];
        muted = new Set();
        $("legend").replaceChildren();
        labels.forEach((label, i) => {
            const item = document.createElement("button");
            item.style.setProperty("--trace", traces[i]);
            item.textContent = label;
            item.setAttribute("aria-pressed", "true");
            item.onclick = () => {
                if (muted.has(i)) muted.delete(i);
                else if (muted.size < labels.length - 1) muted.add(i);
                item.setAttribute("aria-pressed", String(!muted.has(i)));
                drawChart();
            };
            $("legend").append(item);
        });
        const tag = document.createElement("span");
        tag.textContent = unit;
        $("legend").append(tag);
    }

    function drawChart() {
        const ctx = chart.getContext("2d");
        const w = chart.clientWidth, h = chart.clientHeight;
        if (!w || !h) return;
        const scale = window.devicePixelRatio || 1;
        chart.width = Math.round(w * scale);
        chart.height = Math.round(h * scale);
        ctx.scale(scale, scale);
        const metric = $("metric").value;
        const [labels, unit, places] = fields[metric];
        const channels = labels.map((_, i) => i).filter(i => !muted.has(i));
        const value = (f, k) => labels.length > 1 ? f[metric][k] : f[metric];
        const span = Number($("span").value);
        const point = frames[index];
        let end = Math.max(point?.t ?? 0, span);
        if (replay && point) {
            end = Math.max(span, Math.min(frames.at(-1).t, point.t + span * .32));
        }
        const start = end - span;
        let low = Infinity, high = -Infinity;
        const data = [];
        if (point) {
            let a = index;
            while (a > 0 && frames[a - 1].t >= start) --a;
            for (let j = a; j < frames.length && frames[j].t <= end; j++) {
                const row = frames[j];
                data.push(row);
                for (const i of channels) {
                    const v = value(row, i);
                    if (Number.isFinite(v)) {
                        low = Math.min(low, v);
                        high = Math.max(high, v);
                    }
                }
            }
        }
        const have = low <= high;
        if (!have) { low = -1; high = 1; }
        const pad = Math.max((high - low) * .13, 10 ** -places * 2);
        low -= pad;
        high += pad;
        const left = w < 430 ? 44 : 52;
        const width = w - left - 18;
        const x = s => left + (s - start) / span * width;
        const y = v => 11 + (high - v) / (high - low) * (h - 37);
        const line = (a, b, c, d, color) => {
            ctx.beginPath();
            ctx.moveTo(a, b);
            ctx.lineTo(c, d);
            ctx.lineWidth = 1;
            ctx.strokeStyle = color;
            ctx.stroke();
        };
        ctx.font = "11px Consolas, monospace";
        ctx.textBaseline = "middle";
        ctx.textAlign = "right";
        ctx.fillStyle = "#98b8ba";
        for (let n = 0; n <= 4; n++) {
            const v = low + n / 4 * (high - low);
            line(left, y(v), w - 18, y(v), "#295054");
            if (have) ctx.fillText(fmt(v, places), left - 5, y(v), left - 6);
        }
        ctx.textAlign = "center";
        const columns = w < 420 ? 4 : 8;
        for (let n = 0; n <= columns; n++) {
            const t = start + n / columns * span;
            line(x(t), 11, x(t), h - 26, "#295054");
            if (point) ctx.fillText(fmt(t, 1), x(t), h - 11, 37);
        }
        if (have && low < 0 && high > 0) {
            line(left, y(0), w - 18, y(0), "#547b7b");
        }
        for (const i of channels) {
            ctx.lineWidth = 1.8;
            ctx.lineJoin = "round";
            ctx.strokeStyle = traces[i];
            ctx.beginPath();
            let active = false;
            for (const f of data) {
                const v = value(f, i);
                if (!Number.isFinite(v)) { active = false; continue; }
                if (f.gap || !active) ctx.moveTo(x(f.t), y(v));
                else ctx.lineTo(x(f.t), y(v));
                active = true;
            }
            ctx.stroke();
        }
        $("cursor").hidden = true;
        if (point && have && (cursorX !== null || replay)) {
            let picked = point;
            if (cursorX !== null) {
                for (const f of data) {
                    if (Math.abs(x(f.t) - cursorX) < Math.abs(x(picked.t) - cursorX)) picked = f;
                }
            }
            const px = x(picked.t);
            line(px, 9, px, h - 26, "#d9e2e2");
            const lines = [fmt(picked.t, 3, " s")];
            for (const i of channels) {
                const v = value(picked, i);
                lines.push(labels[i] + "  " + fmt(v, places) + " " + unit);
                if (Number.isFinite(v)) {
                    ctx.beginPath();
                    ctx.arc(px, y(v), 3.2, 0, Math.PI * 2);
                    ctx.fillStyle = traces[i];
                    ctx.fill();
                }
            }
            if (cursorX !== null) {
                text("cursor", lines.join("\n"));
                $("cursor").hidden = false;
                const box = $("cursor").offsetWidth;
                $("cursor").style.left = Math.max(0, px + box + 10 > w ?
                    px - box - 10 : px + 10) + "px";
            }
        }
        $("empty").hidden = have;
        text("window", point ? fmt(point.t, 3, " s") + " · " +
            (have ? unit : "暂无有效值") : "时间 / s");
        if (!have) $("empty").querySelector("b").textContent =
            point ? "该时段缺少有效值" : "等待首帧数据";
    }
    $("metric").onchange = () => { legend(); drawChart(); };
    $("span").onchange = drawChart;
    chart.onpointermove = e => {
        cursorX = e.clientX - chart.getBoundingClientRect().left;
        drawChart();
    };
    chart.onpointerleave = () => { cursorX = null; drawChart(); };
    window.addEventListener("resize", drawChart);

    // The bridge and device enforce their own leases. A new epoch must always
    // start with a fresh human action; a stopped hold never renews itself.
    function canDrive() {
        return local && !replay && !busy && !networkError && !stopping &&
            !document.hidden && device.connected === true &&
            device.identity?.mode === 1 && device.ready === true &&
            device.drive_epoch && device.drive_epoch !== blockedEpoch &&
            now() - lastSampleAt < 250 && fresh(device.sample) &&
            [1, 2, 3].includes(device.sample.state);
    }

    const report = $("driveReport");
    const dashboard = document.querySelector(".dashboard");
    const channels = wheels.map((label, i) => {
        const column = document.createElement("div");
        column.style.setProperty("--wheel", colors[i]);
        const peak = document.createElement("b");
        const counts = document.createElement("span");
        column.append(peak, counts);
        $("drivePeaks").append(column);
        return {label, peak, counts};
    });

    function canRecover() {
        const s = device.sample;
        return local && !replay && !busy && !hold && !stopping && !resetting &&
            !networkError && !device.recovering && !document.hidden &&
            device.connected && device.identity?.mode === 1 &&
            typeof device.identity.boot_id === "string" && device.drive_epoch &&
            s?.boot_id === device.identity.boot_id && s.state === 5 &&
            s.reason === 8 && fresh(s) && now() - lastSampleAt < 250 &&
            !device.recording && device.can_recover === true;
    }

    function driveReport(online) {
        const s = device.sample;
        const d = device.last_drive;
        const resettingNow = resetting || device.recovering;
        const fault = s?.state === 5 && s.reason === 8;
        const incident = !!(fault || resettingNow);
        report.hidden = !online || (!incident && !d);
        $("recover").disabled = !canRecover();
        if (report.hidden) return;
        // Never move the direction pad under a held pointer during a run.
        if (report.classList.contains("incident") !== incident) {
            report.classList.toggle("incident", incident);
            if (incident) dashboard.before(report);
            else dashboard.after(report);
        }
        $("driveIncident").hidden = !incident;
        if (incident) {
            const first = wheels[s?.failed_wheel - 1];
            text("incidentTitle", resettingNow ? "正在核对设备重启后的待机状态" :
                "未检测到预期的同向编码器进展" +
                (first ? " · " + first + " 首先触发保护" : ""));
            text("recoverInfo", resettingNow ? "复位不会恢复之前的速度请求。" :
                device.recording ? "请先结束录制，再检查车轮与编码器。" :
                "请检查车轮与编码器。复位会归档故障并重启设备，不会自动续行。" +
                (device.can_recover ? "" : " 当前复位条件未满足。"));
            text("recover", resettingNow ? "复位中…" : "复位到待机");
        }
        const sampled = d?.samples > 0 && validArray(d.peak_ticks, 4) &&
            Array.isArray(d.count_changed) && d.count_changed.length === 4;
        const goal = validArray(d?.target, 3) ? d.target : null;
        text("lastTarget", goal ? "纵向 " + goal[0] + " · 横向 " + goal[1] +
            " mm/s · 偏航 " + goal[2] + " mrad/s" : "未记录目标速度");
        channels.forEach(({label, peak, counts}, i) => {
            peak.textContent = label + "  " + (sampled ?
                fmt(d.peak_ticks[i] / 5, 1, "%") : "—");
            counts.textContent = sampled ? "峰值 · 计数" +
                (d.count_changed[i] ? "有变化" : "未变") : "未采样";
        });
    }

    function controls() {
        const online = !replay && device.connected;
        const live = online && !networkError;
        const ready = canDrive();
        const stale = now() - lastSampleAt >= 250;
        const s = replay ? frames[index]?.s : device.sample;
        text("connection", replay ? "记录回放" : networkError ? "服务中断" :
            live ? device.port + " 已连接" : local ? "未连接" : "离线浏览");
        $("connection").className = "indicator" +
            (replay ? " replay" : live && !stale ? " live" : "");
        text("motorState", replay ? "控制已锁定" : !online ? "等待数据" :
            !s || stale || networkError ? "状态未知" :
            s.state === 5 ? "故障" : s.state === 3 ? "运行中" :
            s.state === 4 ? "停车中" : s.state === 2 ? "待运行" :
            s.state === 1 && ready ? "待机 · 可操控" :
            device.identity?.mode === 0 ? "只读观察" : "待机");
        $("ready").className = "tag" + (ready ? " on" : "");
        text("ready", replay ? "仅回放" : hold ? "按住运行" :
            ready ? "可操控" : online && device.identity?.mode === 0 ? "只读" : "未就绪");
        text("hint", replay ? "回放期间不发送控制指令" :
            !local ? "实时模式请启动本地上位机" :
            !online ? "连接串口后可操控底盘" :
            device.identity?.mode === 0 ? "板上为只读固件，操控需要串口控制固件" :
            !device.identity ? "正在识别板上固件" :
            s?.state === 5 ? "设备已报告故障，请查看故障记录" :
            !s || stale || !fresh(s) ? "等待最新的设备反馈" :
            !ready && !hold ? "等待四轮静止和有效反馈" :
            "按住运行，松开停车 · 相邻方向键可斜移");
        $("padStop").disabled = $("stop").disabled = !online;
        const axis = diagonalAxis($("speed").valueAsNumber);
        text("diagonalSpeed", axis ?
            "斜移 " + fmt(axis * Math.SQRT2, 1) + " · 各轴 " + axis + " mm/s" :
            "斜移需设置 2 至 311 mm/s");
        for (const btn of motions) {
            const [x, y] = direction[btn.dataset.motion];
            btn.disabled = !ready || (!!hold && btn !== hold.button) ||
                (!!x && !!y && !axis);
            btn.classList.toggle("held", btn === hold?.button);
        }
        $("speed").disabled = $("scale").disabled = replay || !!hold;
        $("velocityInputs").hidden = replay;
        $("frameInfo").hidden = !replay;
        text("pilotTitle", replay ? "方向记录" : "方向控制");
        $("port").disabled = !local || busy || online || !device.ports?.length;
        $("connect").disabled = busy || !local || replay ||
            (!online && (!device.ports?.length || !device.ports.includes($("port").value)));
        text("connect", online ? "断开" : "连接");
        $("record").disabled = !live || busy;
        text("recText", device.recording ? "结束录制" : "开始录制");
        $("record").classList.toggle("active", !!device.recording);
        $("export").disabled = busy || replay || !device.has_recording || !!hold;
        $("import").disabled = busy || online;
        $("browse").hidden = replay || online;
        text("startHelp", replay ? "请切换信号或移动时间轴" :
            online ? "等待设备发送有效遥测" : "请连接设备或打开 records.jsonl");
        $("liveTools").hidden = $("recordTools").hidden = replay;
        $("fileTools").hidden = $("replayTools").hidden = !replay;
        document.body.classList.toggle("replaying", replay);
        driveReport(online);
        showNotice();
    }

    async function request(path, payload) {
        if (!local || replay) throw new Error("当前为离线模式");
        const timeout = new AbortController();
        const timer = setTimeout(() => timeout.abort(),
            path === "drive" ? 125 : path === "recover" ? 8000 : 2000);
        try {
            const options = {
                signal: timeout.signal, cache: "no-store", mode: "same-origin",
                redirect: "error"
            };
            if (payload) Object.assign(options, {
                method: "POST", keepalive: path === "stop",
                headers: {"Content-Type": "application/json", "X-FishBot": "1"},
                body: JSON.stringify(payload)
            });
            const res = await fetch("/api/" + path, options);
            const data = await res.json();
            if (!res.ok || (payload && data.ok !== true)) {
                throw new Error(data.error || "上位机请求未成功");
            }
            return data;
        } finally {
            clearTimeout(timer);
        }
    }

    async function stop(force = false) {
        if (!hold && !force) return;
        const op = hold;
        hold = null;
        if (op) clearInterval(op.repeat);
        blockedEpoch = op?.epoch ?? device.drive_epoch;
        if (!local || replay || stopping || (!op && !device.connected)) {
            controls();
            return;
        }
        stopping = true;
        controls();
        try {
            await request("stop", {});
        } catch (err) {
            warn("未确认停车请求，请核对现场状态。" + err.message);
        } finally {
            stopping = false;
            controls();
        }
    }

    const direction = {
        forward: [1, 0, 0], back: [-1, 0, 0], left: [0, 1, 0],
        right: [0, -1, 0], ccw: [0, 0, 1], cw: [0, 0, -1],
        "forward-left": [1, 1, 0], "forward-right": [1, -1, 0],
        "back-left": [-1, 1, 0], "back-right": [-1, -1, 0]
    };
    function matchesDirection(vector, goal) {
        // Only an exact diagonal lights a corner. Preserve the original
        // component indicators for other mixed targets in older records.
        const [vx, vy] = goal;
        const corner = vx && Math.abs(vx) === Math.abs(vy);
        if (vector[2]) return vector[2] * goal[2] > 0;
        if (corner) return vector[0] * vx > 0 && vector[1] * vy > 0;
        return (!vector[0] || !vector[1]) && vector[0] * vx + vector[1] * vy > 0;
    }
    function diagonalAxis(speed) {
        // Integer mm/s. A 45° request drives two wheels at twice the
        // component speed. Round down under both the body and wheel limits.
        if (!Number.isInteger(speed) || speed < 2 || speed > 311) return 0;
        return Math.floor(Math.min(speed / Math.SQRT2, 311 / 2));
    }
    function velocity(button, speed, epoch) {
        const [x, y, z] = direction[button.dataset.motion];
        const linear = x && y ? diagonalAxis(speed) : speed;
        return {vx: x * linear, vy: y * linear,
            wz: z * Math.floor(speed / .1965), drive_epoch: epoch};
    }
    function expired(op) {
        return !canDrive() || op.epoch !== device.drive_epoch ||
            now() - op.last >= 145;
    }
    function start(button, owner) {
        if (hold || !canDrive()) return;
        const speed = $("speed").valueAsNumber;
        if (!Number.isInteger(speed) || speed < 1 || speed > 311) {
            warn("速度应为 1 至 311 mm/s 的整数。");
            return;
        }
        const epoch = device.drive_epoch;
        const payload = velocity(button, speed, epoch);
        if (!payload.vx && !payload.vy && !payload.wz) return;
        const op = {button, owner, epoch, speed, payload, pending: false,
            last: now()};
        hold = op;
        warn("");
        controls();
        async function renew() {
            if (hold !== op) return;
            if (expired(op)) {
                stop();
                return;
            }
            if (op.pending) return;
            op.last = now();
            op.pending = true;
            try {
                await request("drive", op.payload);
            } catch (err) {
                if (hold === op) {
                    stop();
                    warn("速度请求已中止，请松开后重新操作。" + err.message);
                }
            } finally {
                op.pending = false;
            }
        }
        op.repeat = setInterval(renew, 60);
        renew();
    }
    for (const button of motions) {
        button.onpointerdown = e => {
            if (e.button !== 0 || !e.isPrimary || !canDrive() || hold) return;
            e.preventDefault();
            button.setPointerCapture(e.pointerId);
            start(button, e.pointerId);
        };
        button.onlostpointercapture = e => {
            if (hold?.owner === e.pointerId) stop();
        };
        button.onpointermove = e => {
            if (hold?.owner !== e.pointerId) return;
            const rect = button.getBoundingClientRect();
            if (!e.buttons || e.clientX < rect.left || e.clientX > rect.right ||
                e.clientY < rect.top || e.clientY > rect.bottom) stop();
        };
        button.oncontextmenu = e => e.preventDefault();
    }
    for (const event of ["pointerup", "pointercancel"]) {
        window.addEventListener(event, e => {
            if (e.pointerId === hold?.owner) stop();
        }, true);
    }
    const keys = {
        ArrowUp: "forward", KeyW: "forward", ArrowLeft: "left", KeyA: "left",
        ArrowRight: "right", KeyD: "right", ArrowDown: "back", KeyS: "back",
        KeyQ: "ccw", KeyE: "cw",
        Numpad7: "forward-left", Numpad9: "forward-right",
        Numpad1: "back-left", Numpad3: "back-right"
    };
    function heldKey(code) {
        return hold && (code === hold.owner || code === hold.second);
    }
    function combine(code) {
        const pair = [keys[hold.owner], keys[code]];
        const x = pair.find(key => key === "forward" || key === "back");
        const y = pair.find(key => key === "left" || key === "right");
        const corner = x && y &&
            motions.find(b => b.dataset.motion === x + "-" + y);
        if (!corner || hold.second || !diagonalAxis(hold.speed) || expired(hold)) {
            stop();
            return;
        }
        // Update only the next renewal. Never overlap an outstanding
        // request, change the original epoch, or refresh a deadline here.
        hold.second = code;
        hold.button = corner;
        hold.payload = velocity(corner, hold.speed, hold.epoch);
        controls();
    }
    window.addEventListener("keydown", e => {
        if (e.repeat && heldKey(e.code)) e.preventDefault();
        if (e.isComposing || e.repeat) return;
        if (e.code === "Escape" || (e.code === "Space" && hold)) {
            e.preventDefault();
            stop(true);
            return;
        }
        if (e.ctrlKey || e.shiftKey || e.metaKey || e.altKey ||
            e.target.closest("input,select,textarea,[contenteditable]")) return;
        const button = motions.find(b => b.dataset.motion === keys[e.code]) ||
            (["Enter", "Space"].includes(e.code) && e.target.closest("[data-motion]"));
        if (button && (hold || canDrive())) {
            e.preventDefault();
            if (!hold) start(button, e.code);
            else if (!heldKey(e.code)) combine(e.code);
        }
    });
    window.addEventListener("keyup", e => {
        if (heldKey(e.code)) stop();
    });
    for (const event of ["blur", "pagehide"]) {
        window.addEventListener(event, () => stop());
    }
    document.addEventListener("visibilitychange", () => {
        if (document.hidden) stop();
    });
    $("padStop").onclick = $("stop").onclick = () => stop(true);
    $("speed").oninput = () => { $("scale").value = $("speed").value; controls(); };
    $("scale").oninput = () => { $("speed").value = $("scale").value; controls(); };

    function resetData() {
        frames = [];
        index = -1;
        lastSeq = undefined;
        lastSampleAt = -Infinity;
        cursorX = null;
    }
    function display() {
        controls();
        drawValues(frames[index]);
        drawChart();
    }

    let generation = 0;
    async function poll() {
        const ticket = generation;
        if (busy || replay) return;
        try {
            const next = await request("state");
            if (ticket !== generation || replay) return;
            networkError = "";
            const changed = device.connected !== next.connected ||
                (lastSeq != null && next.seq < lastSeq) ||
                device.port !== next.port || (device.identity && next.identity &&
                    (device.identity.boot_id !== next.identity.boot_id ||
                     device.identity.device_id !== next.identity.device_id));
            if (changed) resetData();
            if (!manualProfile) calibration = FishBotPosition.profile(next.imu_profile);
            device = next;
            const ports = device.ports || [];
            if (JSON.stringify(ports) !== $("port").dataset.ports) {
                const saved = device.port || $("port").value;
                $("port").dataset.ports = JSON.stringify(ports);
                $("port").replaceChildren(...(ports.length ? ports : ["未发现串口"])
                    .map(p => new Option(p, p)));
                if (ports.includes(saved)) $("port").value = saved;
            }
            const s = device.sample;
            if (device.connected && s && device.seq !== lastSeq) {
                const recent = device.recent?.length ? device.recent :
                    [{seq: device.seq, sample: s, target: device.target}];
                lastSampleAt = now();
                for (const r of recent) {
                    if (lastSeq != null && r.seq <= lastSeq) continue;
                    const gap = r.gap || (lastSeq != null && r.seq !== lastSeq + 1);
                    frames.push(sampleFrame(r.sample, frames.at(-1), device.identity,
                        device.health, r.target, gap));
                    lastSeq = r.seq;
                    if (frames.length > 1300) frames.shift();
                }
                index = frames.length - 1;
                display();
            } else {
                if (changed || (!s && frames.length)) { resetData(); display(); }
                else controls();
            }
            if (hold && (!canDrive() || device.drive_epoch !== hold.epoch)) stop();
        } catch (err) {
            if (ticket !== generation || replay) return;
            networkError = "本地服务连接中断，请检查上位机进程。";
            if (hold) stop();
            controls();
        }
    }

    async function command(action, payload) {
        if (busy || replay || !local) return;
        busy = true;
        resetting = action === "recover";
        ++generation;
        warn("");
        controls();
        try {
            if (hold) await stop();
            await request(action, payload);
        } catch (err) {
            warn(err.message);
        } finally {
            device.ready = false;
            if (resetting) device.can_recover = false;
            resetting = false;
            busy = false;
            controls();
        }
    }
    $("connect").onclick = () => device.connected ?
        command("disconnect", {}) : command("connect", {port: $("port").value});
    $("record").onclick = () => command("record", {enabled: !device.recording});
    $("recover").onclick = () => {
        if (canRecover()) command("recover", {
            drive_epoch: device.drive_epoch, boot_id: device.identity.boot_id
        });
    };
    $("export").onclick = () => {
        if (local && !replay && device.has_recording && !hold) {
            const a = document.createElement("a");
            a.download = "records.jsonl";
            a.href = "/api/export";
            a.click();
        }
    };

    // Keep uint64 boot IDs intact even in archives created by older hosts.
    function parseArchive(source) {
        const samples = [];
        let identity, health, boot, interrupted = false;
        const lines = source.split(/\r?\n/);
        for (const [i, line] of lines.entries()) {
            if (!line.trim()) continue;
            let row;
            try {
                row = JSON.parse(line.replace(/("boot_id"\s*:\s*)(\d+)/g, '$1"$2"'));
            } catch {
                throw new Error("第 " + (i + 1) + " 行的 JSON 格式有误。");
            }
            if (row?.kind === "error" || row?.frame_gap || row?.quality?.length) {
                interrupted = true;
            }
            if (!["sample", "identity", "health"].includes(row?.kind)) continue;
            if (row.version !== 1 || !/^\d+$/.test(row.boot_id)) {
                throw new Error("第 " + (i + 1) + " 行缺少 FB1 版本或启动标识。");
            }
            if (boot !== row.boot_id) {
                boot = row.boot_id;
                identity = health = undefined;
            }
            if (row.kind === "identity") {
                identity = row;
                let j = samples.length;
                while (j && !samples[j-1].identity && samples[j-1].s.boot_id === boot) --j;
                for (; j < samples.length; ++j) {
                    const f = samples[j];
                    f.identity = row;
                    FishBotPosition.advance(f, samples[j-1], calibration);
                }
            }
            if (row.kind === "health") health = row;
            if (row.kind !== "sample") continue;
            if (![row.cycle, row.end].every(v => Number.isSafeInteger(v) && v >= 0) ||
                !validArray(row.raw_counts, 4) || !validArray(row.applied_ticks, 4) ||
                typeof row.fresh !== "boolean") {
                throw new Error("第 " + (i + 1) + " 行缺少完整的 FB1 采样。");
            }
            samples.push(sampleFrame(row, samples.at(-1), identity, health,
                row.station_target, interrupted));
            interrupted = false;
        }
        if (!samples.length) throw new Error("文件中没有可回放的 FB1 采样。");
        return samples;
    }

    function pause() {
        if (playback) cancelAnimationFrame(playback.id);
        playback = null;
        text("play", "播放");
    }

    $("compareYaw").onclick = () => {
        $("metric").value = "heading";
        legend();
        drawChart();
    };
    $("loadImu").onclick = () => {
        if (!busy && !hold && !stopping) $("imuFile").click();
    };
    $("imuFile").onchange = async () => {
        const file = $("imuFile").files[0];
        $("imuFile").value = "";
        if (!file || busy || hold || stopping) return;
        try {
            if (file.size > 262144) throw new Error();
            const profile = FishBotPosition.profile(JSON.parse(await file.text()));
            if (!profile) throw new Error();
            if (busy || hold || stopping) return;
            manualProfile = true;
            calibration = profile;
            if (replay) {
                pause();
                frames.forEach((f, i) => {
                    delete f.nav;
                    delete f.mismatch;
                    FishBotPosition.advance(f, frames[i-1], calibration);
                });
            } else resetData();
            warn("");
            display();
        } catch {
            warn("无法载入标定，请选择 imu_capture 导出的有效候选 JSON。");
        }
    };

    function seek(i) {
        index = i;
        $("timeline").value = i;
        text("time", fmt(frames[i].t) + " / " + fmt(frames.at(-1).t, 2, " s"));
        display();
    }

    function advance() {
        if (!playback || !replay) return;
        const t = now();
        playback.t += (t - playback.last) / 1000 * Number($("rate").value);
        playback.last = t;
        let j = index;
        while (frames[j + 1]?.t <= playback.t) ++j;
        if (j !== index) seek(j);
        if (index === frames.length - 1) pause();
        else playback.id = requestAnimationFrame(advance);
    }

    $("play").onclick = () => {
        if (playback) return pause();
        if (index === frames.length - 1) seek(0);
        playback = {t: frames[index].t, last: now()};
        text("play", "暂停");
        advance();
    };
    $("timeline").oninput = () => {
        pause();
        seek($("timeline").valueAsNumber);
    };
    function peak() {
        let max = -1, best = 0;
        frames.forEach((f, i) => {
            for (const speed of f.speed) {
                if (Math.abs(speed) <= max) continue;
                max = Math.abs(speed);
                best = i;
            }
        });
        $("peak").disabled = max < 0;
        return best;
    }
    $("peak").onclick = () => {
        pause();
        $("metric").value = "speed";
        legend();
        seek(peak());
    };

    const canImport = () => !busy && !device.connected && !hold && !stopping;
    $("browse").onclick = $("import").onclick = () => {
        if (canImport()) $("file").click();
    };
    $("file").onchange = async () => {
        const file = $("file").files[0];
        $("file").value = "";
        if (!file || !canImport()) return;
        pause();
        busy = true;
        ++generation;
        controls();
        try {
            if (file.size > 64 * 1024 * 1024) {
                throw new Error("文件超过 64 MiB，请分段导入。");
            }
            const samples = parseArchive(await file.text());
            resetData();
            replay = true;
            device = empty();
            frames = samples;
            text("fileName", file.name);
            text("fileCount", frames.length + " 帧");
            $("timeline").max = frames.length - 1;
            $("play").disabled = frames.length < 2;
            $("metric").value = "speed";
            legend();
            warn("");
            seek(peak());
        } catch (err) {
            warn("无法导入记录。" + err.message);
        } finally {
            busy = false;
            controls();
        }
    };
    $("exitReplay").onclick = () => {
        if (busy) return;
        pause();
        ++generation;
        resetData();
        replay = false;
        device = empty();
        warn("");
        display();
    };

    // Only numeric fields are admitted to CSV. Empty cells denote missing data.
    $("csv").onclick = () => {
        if (!replay) return;
        const cols = (label, names) => names.map(n => n + "_" + label);
        const row = values => values.join(",") + "\r\n";
        const lines = [row(["time_s", "cycle", "end_us", "odom_segment",
            "target_vx_mm_s", "target_vy_mm_s", "target_wz_mrad_s",
            ...cols("count", wheels), ...cols("delta", wheels),
            ...cols("mm_s", wheels), ...cols("ticks", wheels),
            ...cols("accel_m_s2", axes), ...cols("gyro_rad_s", axes),
            "voltage_v", "range_mm", "elapsed_us", "x_mm", "y_mm",
            "yaw_rad", "state", "reason", "wheel_yaw_total_rad",
            "pc_x_mm", "pc_y_mm", "pc_yaw_total_rad", "pc_used_gyro",
            "pc_corrected_yaw_rad_s"])];
        const values = (v, labels) => labels.map((_, i) => v?.[i]);
        for (const f of frames) {
            const s = f.s;
            lines.push(row([f.t, s.cycle, s.end, f.segment,
                ...values(f.target, axes),
                ...values(countsValid(s) ? s.raw_counts : null, wheels),
                ...values(f.delta, wheels), ...values(f.speed, wheels),
                ...values(fresh(s) ? s.applied_ticks : null, wheels),
                ...values(f.accel, axes), ...values(f.gyro, axes),
                f.voltage, f.sonar, f.elapsed, ...values(f.pos, axes),
                s.state, s.reason, f.wheel?.[2], ...values(f.nav?.p, axes),
                f.nav ? Number(f.nav.used) : null, f.nav?.rate
            ].map(v => Number.isFinite(v) ? v : "")));
        }
        const link = document.createElement("a");
        link.href = URL.createObjectURL(new Blob(lines, {type: "text/csv"}));
        link.download = "fishbot.csv";
        link.click();
        setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    };

    legend();
    display();
    if (local) {
        async function pump() {
            const begin = now();
            await poll();
            setTimeout(pump, Math.max(0, 100 - (now() - begin)));
        }
        pump();
    }
})();
