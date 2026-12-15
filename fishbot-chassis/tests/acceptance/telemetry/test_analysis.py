"""Independent arithmetic and failure oracles for the offline reducer."""
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.telemetry.analysis import analyze, source_rows
from tools.telemetry.replay import Window


DEVICE = "0123456789abcdef" * 2
BOOT = (1 << 63) + 99
IDENTITY = dict(kind="identity", segment=0, offset=0, length=280, boot_id=BOOT,
                device_id=DEVICE, tx_us=900000, fw="1.1.0", board="4WD V2")


def sample(i, **fields):
    at = 1_000_000 + i * 50_000
    row = dict(
        kind="sample", segment=0, offset=280 + 323 * i, length=323,
        boot_id=BOOT, frame_seq=i + 2, tx_us=at + 1000, cycle=10 + 5 * i,
        release=at, start=at + 10, end=at + 45, sample_us=at + 500,
        commit_us=70, commit_valid=True, fresh=True, odom_valid=True,
        raw_counts=[100, 0, 500, 333], measured=[.1, -.2, .3, -.4],
        raw_valid=15, valid=15, state=1, reason=0,
        sensor_valid=31, imu_kind=1,
        imu_status=0, imu_seq=11 + i * 5, imu_us=at,
        accel_raw=[i, -5, 16384], gyro_raw=[-131, 5, -6],
        accel=[i / 10, -.003, 9.80665], gyro=[-.01745329, .2, .3],
        sonar_status=0, sonar_seq=12 + i, sonar_us=at - 30_000,
        echo_us=2000, echo_reason=1, range_m=.343,
        battery_status=0, battery_seq=13 + i, battery_us=at,
        adc_raw=2800, adc_mv=2000, unfiltered_v=10.04, voltage_v=10.0)
    return dict(row, **fields)


def event(i=1, **fields):
    row = dict(
        kind="event", segment=0, offset=3000 + 170 * i, length=163,
        boot_id=BOOT, tx_us=2_000_000 + i, event_seq=i, source=3,
        at_us=1_020_500, cycle=12, mask=13, status=7, error=0,
        source_seq=1, source_us=1_020_000)
    return dict(row, **fields)


def health(**fields):
    row = dict(kind="health", segment=0, offset=4096, length=283,
               tx_us=3_000_000, cycle=202, first_fault=0,
               observations=200, worst_us=12000, overrun=3,
               missed=2, samples_dropped=14, events_dropped=1,
               p50_us=700, p95_us=900, p99_us=4294967295)
    return dict(row, **fields)


def summary(*records):
    result, = analyze(records)["segments"]
    return result


class Analysis(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)

    def csv(self, name):
        with (self.path / (name + ".csv")).open(
                encoding="utf-8", newline="") as stream:
            return list(csv.DictReader(stream))

    def test_modulo_and_units(self):
        a = sample(0, raw_counts=[4294967295, 0, 500, 333])
        b = sample(1, raw_counts=[2, 4294967293, 500 + 2**31, 5000])
        data = summary(a, b)["encoder"]
        self.assertEqual(data["m1_delta"]["mean"], 3)
        self.assertEqual(data["m2_delta"]["mean"], -3)
        self.assertEqual(data["m2_mps"]["mean"], -.2)
        self.assertEqual(data["m3_delta"]["missing"]["half_modulus"], 1)
        self.assertEqual(data["m4_delta"]["missing"]["jump"], 1)
        self.assertEqual(data["m4_delta"]["valid"], 0)

    def test_raw_partial_failure_does_not_imply_rest(self):
        records = [sample(0), sample(1, raw_valid=13), sample(2)]
        data = analyze(records, self.path)["segments"][0]["encoder"]
        self.assertEqual(data["m2_count"]["valid"], 2)
        self.assertEqual(data["m2_delta"]["valid"], 0)
        self.assertEqual(data["m1_delta"]["mean"], 0)
        self.assertEqual(data["m1_mps"]["valid"], 2)
        middle = self.csv("encoder")[1]
        self.assertEqual(middle["m2_count"], "")
        self.assertIn("m2_count:mask", middle["quality"])
        self.assertEqual(middle["m1_count"], "100")

    def test_clocks_and_freshness(self):
        for source, field, key, limit in (
                ("encoder", "sample_us", "m1_count", 150000),
                ("imu", "imu_us", "accel_raw_x", 50000),
                ("battery", "battery_us", "pin_mv", 500000),
                ("sonar", "sonar_us", "range_m", 250000)):
            for stamp in (0, 1_001_001, 1_001_000 - limit):
                row = sample(0, **{field: stamp})
                metrics = summary(row)
                self.assertEqual(metrics[source][key]["missing"], {"stale": 1})
                other = "battery" if source == "imu" else "imu"
                self.assertEqual(metrics[other]["gaps"], 0)
        row = sample(0, imu_us=0, imu_status=2)
        m = summary(row)["imu"]["gyro_radps_x"]
        self.assertEqual(m["missing"], {"bus_error": 1})

    def test_status_only_time_and_sequence_wrap(self):
        a = sample(0, imu_seq=4294967295)
        b = sample(1, imu_seq=0, imu_us=1_049_900)
        c = sample(2, imu_seq=0, imu_us=1_049_900, imu_status=2,
                   sensor_valid=30)
        d = sample(3, imu_seq=1, imu_us=1_030_000)
        rows = source_rows([a, b, c, c, d], 0, "imu")
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[1]["accel_raw_x"], 1)
        self.assertIn("bus_error", rows[2]["quality"])
        self.assertIn("source_clock", rows[3]["quality"])
        self.assertIsNone(rows[3].get("accel_raw_x"))

    def test_wave_statistics(self):
        s = summary(*(sample(i) for i in range(5)))
        x = s["imu"]["accel_raw_x"]
        self.assertEqual(x["valid"], 5)
        self.assertEqual(x["mean"], 2)
        self.assertAlmostEqual(x["stddev"], 2**.5)
        self.assertEqual(x["rate_hz"], 20)
        self.assertEqual(x["drift_per_s"], 20)
        self.assertEqual(s["imu"]["unobserved"], 16)
        self.assertEqual(s["imu"]["accel_mps2_z"]["max"], 9.80665)
        sat = summary(sample(0, gyro_raw=[32767, -32768, 0]))["imu"]
        self.assertEqual(sat["gyro_raw_x"]["saturated"], 1)
        self.assertEqual(sat["gyro_raw_y"]["saturated"], 1)
        self.assertEqual(sat["gyro_raw_z"]["saturated"], 0)

    def test_sonar_adc_missing_and_outliers(self):
        rows = [sample(i) for i in range(5)]
        rows.append(sample(5, unfiltered_v=9.0, range_m=2.0))
        rows.append(sample(6, sonar_status=3, echo_reason=3, sensor_valid=7,
                           battery_status=4, adc_raw=4095))
        rows.append(sample(7, sonar_status=4, echo_reason=6, echo_us=50000))
        s = analyze(rows, self.path)["segments"][0]
        self.assertEqual(s["sonar"]["no_echo_ratio"], 1/8)
        self.assertEqual(s["sonar"]["echo_us"]["max"], 2000)
        self.assertEqual(s["battery"]["pin_mv"]["valid"], 7)
        for source, key in (("sonar", "range_m"), ("battery", "unfiltered_v")):
            self.assertEqual(s[source][key]["outliers"], [rows[5]["offset"]])
        self.assertEqual(self.csv("sonar")[-1]["observed_echo_us"], "50000")
        self.assertEqual(self.csv("battery")[-2]["observed_adc_raw"], "4095")
        self.assertEqual(self.csv("battery")[-2]["adc_raw"], "")
        noisy = summary(*(sample(i, sonar_status=3, echo_reason=i + 2)
                          for i in range(4)))
        self.assertEqual(noisy["sonar"]["no_echo"], 2)
        self.assertEqual(noisy["sonar"]["reasons"]["5"], 1)

    def test_event_matches_explicit_failure(self):
        bad = sample(1, battery_status=2, sensor_valid=9)
        e = event(source=6, status=2, at_us=1050080, source_seq=14,
                  source_us=1050000)
        records = [sample(0), bad, e]
        rows = source_rows(records, 0, "battery")
        self.assertEqual(rows[1]["gap"], 0)
        self.assertIn("bus_error", rows[1]["quality"])
        self.assertNotIn("event_gap", rows[1]["quality"])
        missed = source_rows([sample(0), sample(1), e], 0, "battery")
        self.assertEqual(missed[1]["gap"], 1)
        self.assertIn("event_gap", missed[1]["quality"])

    def test_timing_and_bounds(self):
        rows = [sample(i, sample_us=1_000_100 + 50001 * i) for i in range(20)]
        s = summary(*rows, health())
        t = s["timing"]
        self.assertEqual(t["wake_us"]["mean"], 10)
        self.assertEqual(t["span_us"]["max"], 35)
        self.assertEqual(t["commit_us"]["mean"], 70)
        self.assertEqual(t["jitter_us"]["max"], 0)
        self.assertEqual(t["interval_us"]["mean"], 50000)
        self.assertEqual(t["total_us"]["p50"], 109)
        self.assertEqual(t["total_us"]["p95"], 118)
        self.assertEqual(t["total_us"]["p99"], 119)
        self.assertEqual(s["device"]["p50_us"], 700)
        self.assertIsNone(s["device"]["p99_us"])
        self.assertIn("overflow", s["device"]["quality"])
        self.assertEqual(s["device"]["overrun"], 3)
        missing = summary(health(stack=0))["device"]
        self.assertEqual(missing["stack"], 0)
        self.assertIn("unavailable_or_zero", missing["quality"])
        other = summary(sample(0, start=1000050, commit_valid=False))["timing"]
        self.assertIsNone(other["span_us"]["mean"])
        self.assertIsNone(other["commit_us"]["mean"])

    def test_stream_gaps_and_segments(self):
        rows = [sample(0), sample(1, frame_gap=2, quality=["frame_gap"]),
                sample(2), sample(3, segment=1)]
        a, b = analyze(rows)["segments"]
        self.assertEqual(a["frame_gaps"], 2)
        self.assertEqual(a["encoder"]["m2_delta"]["valid"], 1)
        self.assertEqual(b["encoder"]["m2_delta"]["valid"], 0)
        err = dict(kind="error", segment=0)
        s = summary(sample(0), err, sample(1))
        self.assertEqual(s["timing"]["interval_us"]["valid"], 0)

    def test_late_event_and_health_across_tx_window(self):
        h = health(first_fault=1, first_reason=7, first_cycle=12,
                   first_done=1020500, first_counts=[1, 0, 2, 3],
                   first_valid=13)
        data = [IDENTITY, sample(0), sample(1), event(error=3), h]
        path = self.path / "records.jsonl"
        path.write_bytes(b"".join(json.dumps(r).encode() + b"\n" for r in data))
        for start in (990000, 1_000_999):
            window = Window(self.path, 0, start, 1_060_000, context=True)
            s = analyze(window, self.path)["segments"][0]
            self.assertEqual(s["encoder"]["m1_delta"]["valid"], 1)
            self.assertEqual(s["encoder"]["m2_delta"]["valid"], 0)
            self.assertEqual(s["first_fault"]["first_cycle"], 12)
            self.assertEqual(s["device"], {})
            self.assertEqual(s["identity"]["boot_id"], BOOT)
            e, = [r for r in self.csv("faults") if r["type"] == "event"]
            self.assertEqual((e["timing_failed"], e["off_failed"]),
                             ("True", "True"))
            last = self.csv("encoder")[-1]
            self.assertEqual(last["quality"].count("m2:event_gap"), 1)

    def test_first_fault_without_fifo_and_cycle_saturation(self):
        a, b = sample(0), sample(1)
        h = health(first_fault=1, first_reason=7, first_cycle=12,
                   first_done=1020500, first_counts=[1, 0, 2, 3],
                   first_valid=13)
        s = summary(a, b, h)
        self.assertEqual(s["encoder"]["m2_delta"]["valid"], 0)
        self.assertEqual(s["encoder"]["m1_delta"]["valid"], 1)
        a["cycle"] = b["cycle"] = 4294967295
        lost = event(cycle=4294967295)
        self.assertEqual(summary(a, b)["encoder"]["m2_delta"]["valid"], 1)
        s = summary(a, b, lost)
        self.assertEqual(s["encoder"]["m2_delta"]["valid"], 0)

    def test_event_sequence_missing_range(self):
        s = summary(event(6), event(9), health())
        self.assertEqual(s["event_gaps"], [[7, 8]])
        self.assertEqual(s["device"]["missed"], 2)
        self.assertEqual(s["device"]["events_dropped"], 1)
        self.assertEqual(s["frame_gaps"], 0)

    def test_independent_reference(self):
        path = self.path / "ref.csv"
        header = ("segment,boot_id,device_id,source,source_us,reference,"
                  "alignment,uncertainty_us\n")
        data = [IDENTITY, sample(0)]
        a = f"0,{BOOT},{DEVICE},battery_v,1000000,10.0,trigger-1,50\n"
        b = f"0,{BOOT},{DEVICE},sonar_m,970000,0.34,trigger-2,20\n"
        path.write_bytes((header + a + b).encode())
        s = analyze(data, references=path)["segments"][0]
        self.assertAlmostEqual(s["battery"]["residual_v"]["mean"], .04)
        self.assertAlmostEqual(s["sonar"]["residual_m"]["mean"], .003)
        for bad in (a + a, b.replace("0.34", "NaN"), b.replace("20\n", "-1\n"),
                    b.replace("970000", "969999"), b.replace("trigger-2", ""),
                    b.replace(DEVICE, "0" * 32), a.replace("battery_v", "V")):
            path.write_bytes((header + bad).encode())
            with self.assertRaises(ValueError):
                analyze(data, references=path)

    def test_stable_output_and_html_encoding(self):
        rows = [dict(IDENTITY, fw="</script><b>"), sample(0), sample(1)]
        metrics = analyze(iter(rows), self.path)
        files = {p: p.read_bytes() for p in self.path.iterdir()}
        self.assertEqual(json.loads(files[self.path / "metrics.json"]), metrics)
        analyze(rows, self.path)
        replay = {p: p.read_bytes() for p in self.path.iterdir()}
        self.assertEqual(files, replay)
        page = files[self.path / "report.html"].decode()
        self.assertNotIn("__FISHBOT", page)
        self.assertNotIn("</script><b>", page)
        self.assertIn(r"\u003c/script>", page)
        self.assertIn('"' + str(BOOT) + '"', page)
        self.assertIn("default-src 'none'", page)

    def test_legacy_and_empty(self):
        self.assertFalse(analyze([], self.path)["segments"])
        legacy = dict(kind="legacy_report", device_log_ms=450, n=480,
                      max_us=650, observations=479, sample_us=50,
                      commit_us=170, hw_api_failures=1,
                      p50_us=100, p95_us=200, p99_us=300,
                      offset=500, length=90, report_offset=0,
                      report_length=590, segment=0)
        for kind in ("log", "legacy_v4"):
            self.assertEqual(summary(dict(kind=kind, segment=0))["device"], {})
        s = summary(legacy)
        self.assertEqual(s["device"]["offset"], 0)
        self.assertEqual(s["device"]["worst_us"], 650)
        self.assertEqual(s["device"]["tx_us"], 450000)
        self.assertIsNone(s["encoder"]["m1_count"]["mean"])


if __name__ == "__main__":
    unittest.main()
