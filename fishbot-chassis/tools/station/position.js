"use strict";

// FB1 carries wheel counts and independently timed IMU samples. This
// observer is local to the display. It never modifies a device request.
const FishBotPosition = (() => {
    const radToDeg = 180 / Math.PI;
    const axisNames = ["x", "y", "z"];
    const same = (a, b) => ["device_id", "config", "git", "board"]
        .every(k => a?.[k] && a[k] === b?.[k]);

    function profile(data) {
        const id = data?.identity;
        const c = data?.candidate;
        const bias = c?.chip_bias_radps;
        const up = c?.chip_up;
        const axes = c?.body_xyz_from_chip;
        if (data?.commissioned !== false || data.status !== "candidate" ||
            !["static", "six"].includes(data.mode) || id?.board !== "4WD V2" ||
            ![1, 2].includes(id.imu_kind) ||
            !/^[a-f0-9]{32}$/.test(id.device_id) ||
            !/^[a-f0-9]{40}$/.test(id.git) ||
            !/^[a-f0-9]{64}$/.test(id.config) ||
            !Array.isArray(bias) || bias.length !== 3 ||
            !bias.every(Number.isFinite) || Math.hypot(...bias) > .12 ||
            typeof up !== "string" || !/^[+-][xyz]$/.test(up)) return null;
        if (data.mode === "six") {
            if (!Array.isArray(axes) || axes.length !== 3 || axes[2] !== up ||
                !axes.every(a => typeof a === "string" && /^[+-][xyz]$/.test(a)) ||
                new Set(axes.map(a => a[1])).size !== 3) return null;
            const order = axes.map(a => a[1]).join("");
            const sign = axes.reduce((n, a) => a[0] === "-" ? -n : n, 1);
            if (sign !== (["xyz", "yzx", "zxy"].includes(order) ? 1 : -1)) {
                return null;
            }
        } else if (axes !== null) return null;
        const i = axisNames.indexOf(up[1]);
        return {id, axis: i, sign: up[0] === "+" ? 1 : -1, up,
            bias: bias[i], mode: data.mode, upright: c.bias_source === "upright"};
    }

    function move(p, dx, dy, turn) {
        const mid = p[2] + turn / 2;
        const sn = Math.sin(mid), cs = Math.cos(mid);
        return [p[0] + cs * dx - sn * dy, p[1] + sn * dx + cs * dy, p[2] + turn];
    }

    function observation(f, calibration) {
        const s = f.s;
        if (s.imu_status !== 0 || !(s.sensor_valid & 1) ||
            s.imu_kind !== calibration.id.imu_kind ||
            !Number.isSafeInteger(s.imu_seq) || s.imu_seq < 0 ||
            s.imu_seq > 0xffffffff || !Number.isSafeInteger(s.imu_us) ||
            s.imu_us <= 0 || !Number.isSafeInteger(s.tx_us) ||
            s.tx_us < s.imu_us || s.tx_us - s.imu_us >= 50000 ||
            !Number.isFinite(f.gyro[calibration.axis])) return null;
        return {at: s.imu_us, seq: s.imu_seq,
            rate: calibration.sign * (f.gyro[calibration.axis] - calibration.bias)};
    }

    function advance(f, previous, calibration) {
        const s = f.s;
        f.heading = [];
        if (!f.pos) return;
        const old = previous?.s;
        const joined = !f.gap && previous?.pos && f.delta.length === 4;
        const [a, b, c, d] = joined ? f.delta.map((v, i) =>
            v * (i % 2 ? -1 : 1) * .076159) : [0, 0, 0, 0];
        const forward = (a + b + c + d) / 4;
        const lateral = (-a + b + c - d) / 4;
        const turn = (-a + b - c + d) / (4 * 196.5);
        const origin = [0, 0, 0];
        const wheel = move(joined ? previous.wheel : origin, forward, lateral, turn);
        f.wheel = wheel;
        f.pos = [wheel[0], wheel[1], Math.atan2(Math.sin(wheel[2]), Math.cos(wheel[2]))];
        f.heading = [wheel[2] * radToDeg];
        if (!calibration) return;
        if (!same(calibration.id, f.identity) || f.identity.boot_id !== s.boot_id ||
            (s.imu_kind !== 0 && s.imu_kind !== calibration.id.imu_kind)) {
            f.mismatch = true;
            return;
        }
        const prev = joined ? previous.nav : null;
        const dt = joined ? (s.end - old.end) / 1e6 : 0;
        // The service core may have published after the encoder endpoint.
        // Defer that reading for at most one interval, never extrapolate.
        const current = observation(f, calibration);
        const pending = current?.at > s.end ? current : null;
        const imu = current && !pending ? current : prev?.pending;
        const seq = (imu?.seq - (prev?.seq ?? 0)) >>> 0;
        const usable = imu && imu.at > (prev?.at ?? 0) && imu.at <= s.end &&
            s.end - imu.at < 50000 && Math.abs(imu.rate) <= 35 &&
            (!prev?.at || (seq > 0 && seq < 0x80000000));
        let correction = 0;
        const used = !!(joined && usable && dt <= .11);
        if (used) {
            // Same wheel quantisation and rate variance as estimate.c.
            const wheelVar = .03 ** 2 + (.076159 / (196.5 * dt)) ** 2 / 24;
            correction = (imu.rate * dt - turn) * wheelVar / (wheelVar + .015 ** 2);
        }
        const base = prev?.p || (joined ? previous.wheel : origin);
        const p = move(base, forward, lateral, turn + correction);
        f.nav = {p, used, pending, at: usable ? imu.at : prev?.at,
            seq: usable ? imu.seq : prev?.seq, rate: used ? imu.rate : null};
        f.heading.push(p[2] * radToDeg);
    }
    return {advance, profile};
})();
if (typeof module !== "undefined") module.exports = FishBotPosition;
