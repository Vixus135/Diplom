import csv
from pathlib import Path
import tempfile
import unittest

from pdl_runtime import Machine, Motion, RunLogs, Snapshot, parse_program


class ReferenceTest(unittest.TestCase):
    def test_roundtrip(self):
        for x in (-110.00000004415, 109.530000000031, 1.5264178742381e-10):
            self.assertEqual(float(Machine.format_value(x)), x)

    def test_endpoint(self):
        goal = (0., -110., 109.53, 0.)
        m = Motion((0., 47.1, -35., 0.), goal, 80, False)
        m.fraction = 1.
        m.lag_elapsed = 1.
        target, done = m.update(goal, .001, 50, (100.,)*4, None, None)
        self.assertTrue(done)
        self.assertEqual(target, goal)

    def test_bias_and_gap(self):
        program = Path(__file__).resolve().parents[1]/'for progs'/'axis_reference_sim.pdl'
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root, lambda _: None)
            vm = Machine(parse_program(program.read_text()), logs)
            center = (0., -110., 109.53, 0.)
            q = (.000182, 0., .000345, 0.)
            moves = []

            def submit(move):
                nonlocal q
                q = move.goal
                if moves and q == center:
                    # Known asymmetric errors, no physics or hardware involved.
                    i = next(i for i in range(4) if moves[-1][i] != center[i])
                    error = -.001 if moves[-1][i] < center[i] else .003
                    q = tuple(x + error if j == i else x for j, x in enumerate(q))
                moves.append(move.goal)

            try:
                for _ in range(10000):
                    vm.tick(.02, Snapshot(q, (0.,)*4), False, submit)
                    if vm.finished:
                        break
                self.assertTrue(vm.finished)
            finally:
                logs.close_all()
            self.assertEqual(len(moves), 161)
            self.assertEqual(moves[0], center)
            self.assertEqual(len((logs.directory/'reference_drift.csv').read_text().splitlines()),101)
            rows = list(csv.DictReader((logs.directory/'axis_reference.csv').read_text().splitlines()))
            self.assertEqual(len(rows), 40)
            for k, row in enumerate(rows):
                i = k//10
                self.assertEqual(float(row['Target']), center[i])
                self.assertEqual(row['Unit'], 'mm' if i == 2 else 'deg')
                self.assertAlmostEqual(float(row['Bias']), .001)
                self.assertAlmostEqual(float(row['SignedGap']), .004)
