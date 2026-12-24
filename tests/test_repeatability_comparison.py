import csv
from pathlib import Path
import tempfile
import unittest

from pdl_runtime import Machine, RunLogs, Snapshot, parse_program
from tools.compare_repeatability import paired, point_data, reference_pairs, fixed_decimal_step


class RepeatabilityComparison(unittest.TestCase):
    def test_rounding(self):
        rows = [{"Cycle": "1", "Approach": tag, "J2": "-109.999",
                 "Target_J2": "-110.000", "Error_J2": "0.000"}
                for tag in ("LOW_TO_CENTER", "HIGH_TO_CENTER")]
        result = paired(rows, 2)
        self.assertEqual(result["bias"], .001)
        self.assertEqual(result["display_step"], .001)
        self.assertEqual(result["max_reported_error_discrepancy"], .001)
        self.assertEqual(result["signed_gap"], 0.)
        with self.assertRaises(ValueError):
            paired(rows[:1], 2)
        self.assertIsNone(fixed_decimal_step(["1e-9", "2e-9"]))

    def test_reference_format(self):
        rows = [{"Axis": "3", "Unit": "mm", "Cycle": "1", "Target": "109.53",
                 "FromLow": "109.5296", "FromHigh": "109.5305",
                 "ErrorLow": "-0.0004", "ErrorHigh": "0.0005"}]
        parsed = paired(reference_pairs(rows, 3), 3)
        self.assertAlmostEqual(parsed["signed_gap"], .0009)
        self.assertAlmostEqual(parsed["bias"], .00005)

    def test_all_axes_script(self):
        source_file = Path(__file__).resolve().parents[1]/"for progs"/"all_axes_repeatability_sim.pdl"
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root, lambda _: None)
            vm = Machine(parse_program(source_file.read_text()), logs)
            q = (1.0668, -109.0799, 109.5303, 19.7736)
            moves = []
            def submit(move):
                nonlocal q
                q = move.goal
                moves.append(q)
            try:
                for _ in range(10000):
                    vm.tick(.02, Snapshot(q, (0.,)*4), False, submit)
                    if vm.finished:
                        break
                self.assertTrue(vm.finished)
            finally:
                logs.close_all()
            self.assertEqual(len(moves), 41)
            self.assertEqual(moves[0], (0., -110., 109.53, 0.))
            self.assertEqual(moves[1:5], [(3., -113., 112.53, 50.),
                (-3., -107., 106.53, -50.), (1.5, -108.5, 111.03, 35.), moves[0]])
            rows = list(csv.DictReader((logs.directory/"all_axes_repeatability.csv").read_text().splitlines()))
            self.assertEqual(len(rows), 40)
            self.assertEqual(len(point_data(rows, 4)["CENTER"]), 10)
            self.assertTrue(all(row["J4"] == "0" for row in rows if row["Point"] == "CENTER"))
