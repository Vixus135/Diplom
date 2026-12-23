import csv
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stdout, redirect_stderr

from tools.comau_calibration_check import HEADER, CalibrationError, assess, main
from comau_telemetry import ProtocolError, load_real_calibration


def measurements(change=None):
    """Entirely synthetic fixture. Never usable as a physical calibration."""
    out = io.StringIO(newline="")
    writer = csv.DictWriter(out, fieldnames=HEADER)
    writer.writeheader()
    for i, t in enumerate((-10, 0, 10, -5, 5)):
        row = dict(zip(HEADER, (
            str(i), "fit" if i < 3 else "check", "true", "true",
            100 + t * 1000, -200 - t * 1000, 42 + t * 2000, 7 + t * 500,
            t, t, t, t, "synthetic fixture only",
        )))
        if change:
            change(row, i)
        writer.writerow(row)
    return out.getvalue().encode()


class OfflineCalibrationTest(unittest.TestCase):
    def test_scales_sign_and_zero(self):
        r = assess(measurements(), 0.01, 0.01)
        self.assertTrue(r["numeric_pass"])
        self.assertFalse(r["verified"])
        a = r["candidate_calibration"]["axes"]
        self.assertFalse(r["candidate_calibration"]["verified"])
        self.assertEqual([x["raw_zero"] for x in a], [100, -200, 42, 7])
        self.assertAlmostEqual(a[0]["si_per_count"], math.pi / 180000)
        self.assertAlmostEqual(a[1]["si_per_count"], -math.pi / 180000)
        self.assertAlmostEqual(a[2]["si_per_count"], 0.001 / 2000)
        self.assertAlmostEqual(a[3]["si_per_count"], math.pi / 90000)
        self.assertEqual(a[2]["unit"], "m")
        self.assertAlmostEqual(r["axes"][1]["check_max_error_display"], 0)

    def test_holds_out_error(self):
        def modify(row, i):
            if i == 3:
                row["tp5_j2_deg"] = -4
        r = assess(measurements(modify), 0.01, 0.01)
        self.assertFalse(r["numeric_pass"])
        self.assertNotIn("candidate_calibration", r)
        self.assertGreater(r["axes"][1]["check_max_error_display"], 0.01)

    def test_bad_fit(self):
        def modify(row, i):
            if i == 1:
                row["tp5_j1_deg"] = 2
        r = assess(measurements(modify), 0.01, 0.01)
        self.assertFalse(r["numeric_pass"])

    def test_unhealthy_input_rejected(self):
        for flag in ("link_ok", "module_ok"):
            with self.subTest(flag=flag), self.assertRaises(CalibrationError):
                assess(measurements(lambda row, i: row.update({flag: "false"})), 0.01, 0.01)

    def test_dint_and_nonfinite_and_empty_rejected(self):
        for col, value in (("raw_j1", "2147483648"), ("raw_j4", "1.5"),
                           ("tp5_j1_deg", "nan"), ("tp5_j3_mm", "inf"), ("evidence", "")):
            with self.subTest(col=col, value=value), self.assertRaises(CalibrationError):
                assess(measurements(lambda row, i: row.update({col: value})), 0.01, 0.01)

    def test_duplicate_ids_rejected(self):
        with self.assertRaises(CalibrationError):
            assess(measurements(lambda row, i: row.update(sample_id="same")), 0.01, 0.01)

    def test_empty_template_and_bad_tolerance(self):
        with self.assertRaises(CalibrationError):
            assess((",".join(HEADER) + "\n").encode(), 0.01, 0.01)
        for t in (0, -1, float("nan"), float("inf")):
            with self.subTest(t=t), self.assertRaises(CalibrationError):
                assess(measurements(), t, 0.01)

    def test_independent_check_repeated_and_extrapolated(self):
        for raw, tp5 in ((100, 0), (11100, 11)):
            def modify(row, i):
                if i == 3:
                    row.update(raw_j1=raw, tp5_j1_deg=tp5)
            r = assess(measurements(modify), 0.01, 0.01)
            self.assertFalse(r["axes"][0]["passed"])

    def test_constant_channel_and_small_span(self):
        r = assess(measurements(lambda row, i: row.update(raw_j1=123)), 0.01, 0.01)
        self.assertFalse(r["axes"][0]["passed"])
        self.assertFalse(assess(measurements(), 3, 3)["numeric_pass"])

    def test_bom_accepted(self):
        self.assertTrue(assess(b"\xef\xbb\xbf" + measurements(), 0.01, 0.01)["numeric_pass"])

    def test_candidate_rejected_by_real_bridge_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            src, dst = Path(d) / "measurements.csv", Path(d) / "candidate.json"
            src.write_bytes(measurements())
            args = [str(src), "--angular-tol-deg", "0.01", "--linear-tol-mm", "0.01",
                    "--candidate", str(dst)]
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                self.assertEqual(main(args), 0)
                data = dst.read_bytes()
                self.assertFalse(json.loads(data)["verified"])
                with self.assertRaises(ProtocolError):
                    load_real_calibration(dst)
                self.assertEqual(main(args), 2)
                self.assertEqual(data, dst.read_bytes())

    def test_no_candidate_on_failed_check(self):
        with tempfile.TemporaryDirectory() as d:
            src, dst = Path(d) / "bad.csv", Path(d) / "candidate.json"
            src.write_bytes(measurements(lambda row, i: row.update(raw_j1=123)))
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                self.assertEqual(main([str(src), "--angular-tol-deg", "0.01",
                                       "--linear-tol-mm", "0.01", "--candidate", str(dst)]), 1)
            self.assertFalse(dst.exists())


if __name__ == "__main__":
    unittest.main()
