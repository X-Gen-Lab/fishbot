"""Evaluate recorded T07/T08 measurements. The reference must be external to wheel odometry."""
import csv
from decimal import Decimal, InvalidOperation
from pathlib import Path
import sys
from statistics import mean


def number(text):
    # CSV limits are inclusive. Do not round-trip decimal data through float.
    try:
        n = Decimal(str(text))
    except InvalidOperation as exc:
        raise ValueError('invalid decimal input') from exc
    if not n.is_finite():
        raise ValueError('non-finite input')
    return n


def check_t07(rows):
    groups = {}
    minimum, maximum = Decimal('0.005'), Decimal('0.015')
    for row in rows:
        target = number(row['target_mps'])
        trial = int(row['trial'])
        resolution = number(row['resolution_mps'])
        t = number(row['t_s'])
        measured = number(row['measured_mps'])
        if not target or trial not in (1, 2, 3) or resolution <= 0:
            raise ValueError('bad trial, zero target, or resolution')
        samples = groups.setdefault((target, trial), [])
        if 2 <= t < 4:
            samples.append((t, measured, resolution))
    targets = {v for v, _ in groups}
    if not any(v < 0 for v in targets) or not any(v > 0 for v in targets):
        raise ValueError('need both forward and reverse steps')
    passed = True
    for target in sorted(targets):
        for trial in range(1, 4):
            samples = groups.get((target, trial), [])
            if (not samples or samples[0][0] > 2 + maximum or samples[-1][0] < 4 - maximum or
                    any(not minimum <= b[0] - a[0] <= maximum for a, b in zip(samples, samples[1:]))):
                raise ValueError(f'incomplete 100 Hz window {target} {trial}')
            error = mean(abs(x - target) for _, x, _ in samples)
            limit = max(abs(target) * Decimal('0.05'), mean(r for _, _, r in samples))
            print(f'T07 {target:+.3f} m/s trial={trial} MAE={error:.5f} limit={limit:.5f}')
            passed &= error <= limit
    return passed


def check_t08(rows):
    jobs = {'forward': (2, Decimal('0.1')), 'turn': (360, Decimal(10)),
            'lateral': (1, Decimal('0.1'))}
    seen = set()
    passed = True
    for row in rows:
        mode, trial = row['mode'], int(row['trial'])
        if mode not in jobs or (mode, trial) in seen or trial not in (1, 2, 3):
            raise ValueError('duplicate or invalid trial')
        seen.add((mode, trial))
        goal, limit = jobs[mode]
        measured, estimated = number(row['external']), number(row['wheel'])
        error = abs(measured - estimated)
        print(f'T08 {mode} trial={trial} external={measured} wheel={estimated} error={error:.5f}')
        if abs(measured - goal) > limit:
            raise ValueError(f'incomplete external reference for {mode}')
        if mode == 'turn':
            passed &= error <= limit
        else:
            passed &= error * goal <= limit * measured
    expected = {(mode, n) for mode in jobs for n in range(1, 4)}
    if seen != expected:
        raise ValueError('need three independent runs of each Mecanum maneuver')
    return passed


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] not in ('T07', 'T08'):
        raise SystemExit('python3 bench.py T07|T08 measurements.csv')
    with Path(sys.argv[2]).open(encoding='utf-8-sig', newline='') as handle:
        ok = {'T07': check_t07, 'T08': check_t08}[sys.argv[1]](csv.DictReader(handle))
    print('PASS' if ok else 'FAIL')
    raise SystemExit(0 if ok else 1)
