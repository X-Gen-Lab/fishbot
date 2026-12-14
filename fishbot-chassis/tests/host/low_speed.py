"""Challenge the production controller through the same SIL port as the 27 cases."""
import argparse
import csv
import io
from pathlib import Path
import struct
import subprocess

if not __debug__:
    raise RuntimeError("Low-speed test requires enabled assertions")
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("runner", type=Path)
parser.add_argument("--baseline", action="store_true")
args = parser.parse_args()
runner = args.runner.resolve()
layout = int(not args.baseline)
count_m = .000103133 if args.baseline else .000076159


def run(x, y, yaw, layout, steps, block=None, load=0):
    inputs = f"20261213 {layout} {steps} 0 0\n" + "".join(
        f"{x} {y} {yaw} {1 if block is not None and i >= block else load}\n" for i in range(steps))
    output = subprocess.run([runner], input=inputs, text=True, capture_output=True, check=True)
    rows = [{k: float(v) for k, v in row.items() if k in
             {"x", "state", "reason", "disabled", "t0", "t1", "w0", "w1", "d0", "d1"}}
            for row in csv.DictReader(io.StringIO(output.stdout))]
    assert len(rows) == steps
    return rows


def binary32(v):
    return struct.unpack("f", struct.pack("f", v))[0]


# Retain the exact d92be07 vectors and derive the new zero-wheel pivots
# independently of the generated profile.
diff_pivot = .045 if args.baseline else .25 * .177 / 2
x_pivot_y = .014 if args.baseline else .05 - .125 * (.177 + .216) / 2
for encode in (float, binary32):
    for sign in (-1, 1):
        for yaw in (-.25, .25):
            rows = run(encode(sign * diff_pivot), 0, encode(yaw), 0, 520)
            zero = 0 if yaw * sign > 0 else 1
            assert all(r["state"] == 3 and r[f"t{zero}"] == r[f"w{zero}"] == r[f"d{zero}"] == 0
                       for r in rows[14:])
            assert rows[-1][f"w{1-zero}"] * sign > 0
        rows = run(encode(sign * .05), encode(sign * x_pivot_y), encode(sign * .125), 1, 520)
        assert all(r["state"] == 3 and r["t0"] == r["w0"] == r["d0"] == 0 for r in rows[14:])
print("PASS differential and X pivots at two precisions, both signs")

for v in (.0001, .00033, .0005, .001, .005, .006, .008, .012):
    rows = run(v, 0, 0, layout, 5200, block=5000)
    assert all(r["state"] == 3 for r in rows[14:5000]), v
    travel = rows[4999]["x"] - rows[3999]["x"]
    assert abs(travel - 10*v) < count_m, (v, travel)
    index = next(i for i, r in enumerate(rows) if r["state"] == 5)
    assert all(r["reason"] == 8 and r["disabled"] for r in rows[index:])
    if v >= .001:
        assert index <= 5030, (v, index)
    print("PASS shaft speed", v, "10 s travel", travel, "stalled at", index)

for load in (2, 18):
    for sign in (-1, 1):
        for speed in (.00025, .001, .046, .25):
            rows = run(sign * speed, 0, 0, layout, 6300, block=5500, load=load)
            assert all(r["state"] == 3 for r in rows[14:5500]), (speed, sign, load)
            assert (rows[5499]["x"] - rows[4499]["x"]) * sign > 0
            first = next(i for i, r in enumerate(rows) if r["state"] == 5)
            assert all(r["reason"] == 8 and r["disabled"] for r in rows[first:])
            print("PASS sustained load", load, "speed", sign * speed, "stalled at", first)
