"use strict";

// Run the real station handlers with a local clock and intercepted requests.
// No serial port, server, browser, or additional npm packages are needed.
const assert = require("node:assert/strict");
const {readFileSync} = require("node:fs");
const {join} = require("node:path");
const {runInNewContext} = require("node:vm");

const asset = name =>
    readFileSync(join(__dirname, "../../tools/station", name), "utf8");
const html = asset("index.html");
const scripts = [...html.matchAll(/<script[^>]+src="\.\/([^"]+\.js)"/g)]
    .map(match => asset(match[1]));
const flush = () => new Promise(resolve => setImmediate(resolve));

function element() {
    const classes = new Set();
    return {
        dataset: {}, style: {setProperty() {}},
        classList: {
            contains: key => classes.has(key),
            toggle: (key, on) => on ? classes.add(key) : classes.delete(key)
        },
        closest: () => null,
        append() {}, replaceChildren() {}, setAttribute() {},
        insertRow: element, insertCell: element, getContext() {},
        setPointerCapture() {}
    };
}

async function rig(speed = 50, connected = true) {
    const elements = new Map(), buttons = {}, listeners = {}, calls = [];
    const get = id => {
        if (!elements.has(id)) elements.set(id, element());
        return elements.get(id);
    };
    for (const [_, motion] of html.matchAll(/data-motion="([^"]+)"/g)) {
        buttons[motion] = element();
        buttons[motion].dataset.motion = motion;
    }
    get("speed").valueAsNumber = speed;
    get("metric").value = "speed";
    const on = (name, fn) => { listeners[name] = fn; };
    const document = {
        getElementById: get, createElement: element, body: element(),
        querySelector: get, querySelectorAll: () => Object.values(buttons),
        addEventListener: on
    };
    const sample = {
        kind: "sample", version: 1, boot_id: "1", cycle: 1, state: 1,
        end: 1000, sample_us: 1001, tx_us: 1002, fresh: true,
        raw_counts: [0, 0, 0, 0], applied_ticks: [0, 0, 0, 0]
    };
    const state = {
        connected, identity: {mode: 1}, seq: 1, sample,
        ready: true, drive_epoch: "one", ports: []
    };
    const sim = {
        clock: 0, buttons, calls, document, state, get, sample,
        key: (code, type = "keydown", repeat = false) =>
            listeners[type]({code, repeat, target: document.body, preventDefault() {}}),
        listeners
    };
    const env = {
        document, addEventListener: on,
        location: {protocol: "http:", hostname: "127.0.0.1"},
        performance: {now: () => sim.clock}, AbortController, Option: element,
        setInterval(fn, ms) { assert.equal(ms, 60); sim.renew = fn; },
        clearInterval() { sim.renew = null; },
        setTimeout(fn, ms) { if (ms <= 100) sim.poll = fn; },
        clearTimeout() {},
        async fetch(path, options) {
            if (options.body) {
                calls.push({path, ...JSON.parse(options.body)});
                if (sim.pending) await sim.pending;
            } else assert.equal(path, "/api/state");
            return {ok: true, json: async () => options.body ? {ok: true} : state};
        }
    };
    env.window = env;
    for (const source of scripts) runInNewContext(source, env);
    await flush();
    return sim;
}

const drive = (vx, vy, wz = 0) =>
    ({path: "/api/drive", vx, vy, wz, drive_epoch: "one"});
const stop = {path: "/api/stop"};

async function check() {
    for (const [key, speed, expected] of [
        ["KeyW", 1, drive(1, 0)], ["KeyQ", 311, drive(0, 0, 1582)],
        ["KeyE", 311, drive(0, 0, -1582)], ["ArrowLeft", 311, drive(0, 311)]
    ]) {
        const s = await rig(speed);
        s.key(key);
        s.key(key, "keyup");
        assert.deepEqual(s.calls, [expected, stop]);
    }
    for (const invalid of [NaN, 0, 4.5, 312]) {
        const s = await rig(invalid);
        s.key("Numpad9");
        assert.deepEqual(s.calls, []);
    }
    const corners = [
        ["forward-left", "Numpad7", 1, 1], ["forward-right", "Numpad9", 1, -1],
        ["back-left", "Numpad1", -1, 1], ["back-right", "Numpad3", -1, -1]
    ];
    for (const [motion, key, x, y] of corners) {
        for (const [speed, axis] of [[1, 0], [2, 1], [50, 35], [311, 155]]) {
            const s = await rig(speed);
            assert.equal(s.buttons[motion].disabled, !axis);
            s.key(key);
            if (!axis) {
                assert.deepEqual(s.calls, []);
                continue;
            }
            assert.deepEqual(s.calls, [drive(x * axis, y * axis)]);
            const {vx, vy} = s.calls[0];
            assert.ok(Math.hypot(vx, vy) <= speed);
            const wheels = [Math.abs(vx + vy), Math.abs(vx - vy)];
            assert.deepEqual(wheels.sort((a, b) => a - b), [0, axis * 2]);
            s.key(key, "keyup");
            assert.deepEqual(s.calls.at(-1), stop);
        }
    }
    for (const [first, second, a, b] of [
        ["KeyW", "KeyA", drive(50, 0), drive(35, 35)],
        ["ArrowRight", "ArrowUp", drive(0, -50), drive(35, -35)],
        ["KeyA", "ArrowDown", drive(0, 50), drive(-35, 35)],
        ["KeyS", "KeyD", drive(-50, 0), drive(-35, -35)]
    ]) {
        for (const release of [first, second]) {
            const s = await rig();
            let finish;
            s.pending = new Promise(resolve => { finish = resolve; });
            s.key(first);
            s.key(second);
            await s.renew();
            assert.deepEqual(s.calls, [a]);
            finish();
            await flush();
            s.clock = 60;
            await s.renew();
            assert.deepEqual(s.calls, [a, b]);
            const delayed = s.renew;
            s.key(release, "keyup");
            await flush();
            s.key(first, "keydown", true);
            await delayed();
            assert.deepEqual(s.calls, [a, b, stop]);
            assert.equal(s.renew, null);
        }
    }
    for (const cancel of [
        s => s.key("KeyS"), s => s.key("KeyQ"), s => s.key("Escape"),
        s => s.listeners.blur(),
        s => { s.document.hidden = true; s.listeners.visibilitychange(); },
        s => { s.key("KeyD"); s.key("KeyA"); },
        s => { s.clock = 145; s.key("ArrowLeft"); },
        s => { s.state.drive_epoch = "two"; s.key("KeyD"); }
    ]) {
        const s = await rig();
        s.key("KeyW");
        cancel(s);
        assert.deepEqual(s.calls, [drive(50, 0), stop]);
        assert.equal(s.renew, null);
    }
    const touch = await rig();
    touch.buttons["back-right"].onpointerdown({
        pointerId: 1, button: 0, isPrimary: true, preventDefault() {}
    });
    touch.listeners.pointerup({pointerId: 2});
    assert.deepEqual(touch.calls, [drive(-35, -35)]);
    touch.listeners.pointercancel({pointerId: 1});
    assert.deepEqual(touch.calls.at(-1), stop);
    const replay = await rig(50, false);
    const file = replay.get("file");
    file.files = [{text: () => JSON.stringify({
        ...replay.sample, station_target: [35, -35, 0]
    })}];
    await file.onchange();
    replay.key("Numpad9");
    assert.deepEqual(replay.calls, []);
    assert.deepEqual(Object.keys(replay.buttons).filter(motion =>
        replay.buttons[motion].classList.contains("recorded")), ["forward-right"]);
    console.log("PASS station direction, diagonal limits, release and replay");
}

check().catch(err => { console.error(err); process.exitCode = 1; });
