"use strict";
const assert = require("node:assert/strict");
const {profile, advance} = require("../../tools/station/position.js");

const identity = {
    device_id: "a".repeat(32), git: "b".repeat(40), config: "c".repeat(64),
    board: "4WD V2", imu_kind: 2, boot_id: "1"
};
const candidate = {
    chip_up: "-x", chip_bias_radps: [.01, .02, .03],
    body_xyz_from_chip: ["+y", "-z", "-x"]
};
const source = {identity, candidate, mode: "six", status: "candidate", commissioned: false};
const cal = profile(source);
assert.equal(cal.axis, 0);
assert.equal(cal.sign, -1);
assert.equal(profile(null), null);
assert.equal(profile({...source, commissioned: true}), null);
for (const change of [
    {body_xyz_from_chip: ["+y", "+z", "-x"]},
    {body_xyz_from_chip: ["+y", "+y", "-x"]}, {chip_up: null},
    {chip_up: "+x"}, {chip_bias_radps: [NaN, 0, 0]}, {chip_bias_radps: [1, 0, 0]}
]) assert.equal(profile({...source, candidate: {...candidate, ...change}}), null);

function frame(prev, seq, delta = [0, 0, 0, 0], changes = {}, gyro = [.01, .02, .03]) {
    const end = (prev?.s.end || 0) + 50000;
    const f = {s: {boot_id: "1", end, imu_us: end - 2000, tx_us: end + 5000,
        imu_seq: seq, imu_kind: 2, imu_status: 0, sensor_valid: 1, ...changes},
    gyro, identity, pos: [0, 0, 0], gap: !prev, delta};
    advance(f, prev, cal);
    return f;
}

const first = frame(null, 0xffffffff);
assert.equal(first.nav.used, false);
const f = frame(first, 0, [100, -100, 100, -100]);
assert.equal(f.nav.used, true);
assert.ok(Math.abs(f.nav.p[0] - 7.6159) < 1e-9);
assert.equal(f.nav.p[2], 0);
assert.equal(frame(f, 0).nav.used, false);
assert.equal(frame(f, 0xfffffffe).nav.used, false);
assert.equal(frame(f, 1, undefined, {imu_us: 100000}).nav.used, false);
assert.equal(frame(f, 1, undefined, {imu_status: 1}).nav.used, false);
assert.equal(frame(f, 1, undefined, {sensor_valid: 0}).nav.used, false);
assert.equal(frame(f, 1, undefined, {imu_kind: 1}).mismatch, true);
const future = frame(f, 1, undefined, {imu_us: 151000}, [-.99, 0, 0]);
assert.equal(future.nav.used, false);
const aligned = frame(future, 2, undefined, {imu_us: 201000});
assert.equal(aligned.nav.used, true);
assert.equal(aligned.nav.at, 151000);
assert.equal(aligned.nav.rate, 1);
assert.ok(aligned.nav.p[2] > .039 && aligned.nav.p[2] < .041);
assert.equal(frame(aligned, 3).nav.at, 248000);
const side = frame(first, 0, [-100, -100, 100, 100]);
assert.ok(Math.abs(side.nav.p[1] - 7.6159) < 1e-9);
const wrong = {...side, identity: {...identity, device_id: "e".repeat(32)}};
delete wrong.nav;
advance(wrong, first, cal);
assert.equal(wrong.mismatch, true);
assert.equal(wrong.nav, undefined);
let loop = first;
for (let seq = 0; seq < 200; ++seq) {
    loop = frame(loop, seq, [-100, -100, -100, -100], {imu_status: 1});
}
assert.ok(loop.heading[0] > 360);
assert.ok(Math.abs(loop.pos[2]) < Math.PI);
assert.equal(loop.heading[1], loop.heading[0]);
const broken = frame(null, 200);
advance(broken, loop, cal);
assert.deepEqual(broken.nav.p, [0, 0, 0]);
console.log("PASS station position, signs, binding, timing and unwrapped heading");
