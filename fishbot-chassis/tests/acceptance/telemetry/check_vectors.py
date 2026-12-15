"""Compare C99 FB1 bytes and Host fields to independent golden vectors."""
import base64
import json
from pathlib import Path
import struct
import subprocess
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.telemetry.protocol import decode_line

if not __debug__:
    raise RuntimeError("Vector test requires enabled assertions")


U32 = 2**32 - 1
BOOT = 0x0123456789abcdef
TYPES = ("identity", "sample", "health", "event")
FORMATS = ("<16s40s64s12s24s12sIBB",
           "<I5Q4I4fII5BH5B4h3Q3I6h2iI9f7B",
           "<3IQ23I5Q3i4I3B",
           "<IQI4BiIQ5IQ6h2iIB")


def envelope(kind, payload, seq=1, tx=1, boot=BOOT, version=1, size=None):
    if size is None:
        size = len(payload)
    header = struct.pack("<BBHQIQ", version, kind, size, boot, seq, tx)
    raw = header + payload
    crc = struct.pack("<I", zlib.crc32(raw))
    return b"@FB1 " + base64.b64encode(raw + crc)


def reference(kind, seq, **fields):
    flat = []
    for key, value in fields.items():
        if key == "device_id":
            flat.append(bytes(16) if value is None else bytes.fromhex(value))
        elif isinstance(value, str):
            flat.append(value.encode("ascii"))
        elif isinstance(value, list):
            flat.extend(value)
        elif value is None:
            flat.append(float("nan"))
        else:
            flat.append(value)
    payload = struct.pack(FORMATS[kind - 1], *flat)
    assert len(payload) == (174, 207, 183, 89)[kind - 1]
    tx = seq * 1_000_000
    line = envelope(kind, payload, seq=seq, tx=tx)
    crc = zlib.crc32(base64.b64decode(line[5:])[:-4])
    fields.update(kind=TYPES[kind - 1], version=1, payload_length=len(payload),
                  boot_id=BOOT, frame_seq=seq, tx_us=tx, crc32=crc)
    if kind == 2:
        good = seq == 2
        fields.update(fresh=True, commit_valid=True, odom_valid=good,
                      imu_fused=False, off_requested=True, disabled=good,
                      off_failed=not good, timing_failed=False,
                      commissioned=False, permitted=False,
                      physical_off_confirmed=False, after_grant=False,
                      arm_deferred=False)
    return line, fields


def vectors():
    """Synthetic input values are specified independently of decoder layout."""
    for start in (0, 4):
        good = not start
        yield reference(
            1, start + 1,
            device_id="000102030405060708090a0b0c0d0e0f" if good else None,
            git="0123456789abcdef0123456789abcdef01234567",
            config="0123456789abcdef" * 4, fw="1.1.0", sdk="v6.1.1",
            board="4WD V2", period_us=10000, mode=0, commissioned=0)
        yield reference(
            2, start + 2, cycle=198 if good else 598,
            release=1980000 if good else 5980000,
            start=1980050 if good else 5980050,
            end=1980125 if good else 5980320,
            sample_us=1980420 if good else 5980530,
            previous=1980125 if good else 5970125,
            raw_counts=([123456789, 42, 4294967290, 0x01020304]
                        if good else [0, U32, 1, 2**31]),
            measured=[-.125, 0, .03125, .5] if good else [0] * 4,
            commit_us=45 if good else 72, wakes=1,
            raw_valid=15 if good else 13, valid=15 if good else 0, boot=3,
            state=1 if good else 5, reason=0 if good else 7,
            flags=55 if good else 83, failed_wheel=0 if good else 2,
            write_mask=0 if good else 1, fault_write_mask=0 if good else 3,
            off_failed_mask=0 if good else 9,
            write_failed_mask=0 if good else 2,
            applied_ticks=[0] * 4 if good else [-500, 0, 0, 500],
            imu_us=1979000 if good else 5979000,
            sonar_us=1950000 if good else 5950000,
            battery_us=1900000 if good else 5900000,
            imu_seq=197 if good else U32, sonar_seq=19 if good else 59,
            battery_seq=9 if good else 29,
            accel_raw=[4096, -8192, 16384] if good else [-32768, -1, 32767],
            gyro_raw=[-131, 0, 262] if good else [1, 32767, -32768],
            adc_raw=1234 if good else -(2**31),
            adc_mv=2341 if good else 2**31 - 1,
            echo_us=4000 if good else 0,
            accel=[2.5, -5., 10.] if good else [0.] * 3,
            gyro=[-.015625, 0., .03125] if good else [0.] * 3,
            range_m=.6875 if good else None,
            unfiltered_v=11.75 if good else None,
            voltage_v=11.5 if good else None, sensor_valid=31 if good else 1,
            echo_reason=1 if good else 2, imu_status=0 if good else 5,
            sonar_status=0 if good else 3, battery_status=0 if good else 2,
            imu_kind=1 if good else 2, led_failed=0 if good else 1)
        yield reference(
            3, start + 3, cycle=298 if good else 698, missed=0 if good else 2,
            worst_us=981 if good else 10100,
            observations=298 if good else 2**32 + 1,
            p50_us=400 if good else 500,
            p95_us=500 if good else 1200, p99_us=600 if good else U32,
            overrun=0 if good else 3, wake_us=101 if good else 0,
            span_us=102 if good else 0, compute_us=103 if good else 0,
            commit_peak_us=104 if good else 0, copy_us=105 if good else 0,
            off_failures=0 if good else 4, driver_off_failures=0 if good else 5,
            timing_faults=0 if good else 6, faults=0 if good else 7,
            events_dropped=0 if good else U32, samples_dropped=0 if good else 9,
            queue_peak=4 if good else 32, stack=3001 if good else 0,
            service_stack=2002 if good else 0, diag_stack=1003 if good else 0,
            heap_min=140000 if good else 0, largest=120000 if good else 0,
            first_cycle=0 if good else 598, first_wakes=0 if good else 1,
            first_release=0 if good else 5980000,
            first_start=0 if good else 5980050,
            first_end=0 if good else 5980320,
            first_prior=0 if good else 5970125,
            first_done=0 if good else 5980530,
            cause=0 if good else -(2**31), cleanup=0 if good else 2**31 - 1,
            watchdog=0 if good else -1,
            first_counts=[0] * 4 if good else [0, U32, 1, 2**31],
            first_valid=0 if good else 13, first_reason=0 if good else 7,
            first_fault=0 if good else 1)
        yield reference(
            4, start + 4, event_seq=1 if good else 2,
            at_us=3922400 if good else 5980600, cycle=392 if good else 599,
            source=1 if good else 2, phase=7, mask=9 if good else 0,
            status=0, error=-1 if good else 0, related_seq=0 if good else 1,
            related_us=0 if good else 3922400, raw_counts=[0] * 4, source_seq=0,
            source_us=0, accel_raw=[0] * 3, gyro_raw=[0] * 3, adc_raw=0,
            adc_mv=0, echo_us=0, echo_reason=0)


def main(binary):
    actual = subprocess.check_output([binary, "--vectors"]).splitlines()
    for raw, (expected, fields) in zip(actual, vectors(), strict=True):
        assert raw == expected, fields["frame_seq"]
        decoded = decode_line(raw)
        assert decoded == fields, (decoded, fields)
        json.dumps(decoded, allow_nan=False)
    print("PASS C99 to Host, 8 FB1 normal/boundary vectors and every field")


if __name__ == "__main__":
    main(sys.argv[1])
