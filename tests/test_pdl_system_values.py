"""Diagnostic controller parameters and simulation-clock PDL regression."""
import json
import tempfile
import unittest

from pdl_runtime import Machine, PdlError, RunLogs, Snapshot, parse_program
from pdl_telemetry import RunTelemetry


class SystemValuesTests(unittest.TestCase):
    def make_vm(self, root, body, declarations=""):
        source = f"PROGRAM diagnostic PROG_ARM = 1\n{declarations}\nBEGIN\n{body}\nEND diagnostic"
        self.messages = []
        logs = RunLogs(root, self.messages.append)
        vm = Machine(parse_program(source), logs)
        logs.telemetry = RunTelemetry(logs.directory, "diagnostic", source, .001)
        self.addCleanup(logs.close_all)
        self.addCleanup(lambda: logs.telemetry.finish(completed=vm.finished, reason="test", pdl_files=logs.file_stats))
        return vm

    def tick(self, vm, time):
        vm.tick(.001, Snapshot((0.,)*4, (0.,)*4, time), False,
                lambda _: self.fail("unexpected motion"))

    def test_static_diagnostics_and_multidimensional_indices(self):
        with self.subTest():
            root = self.enterContext(tempfile.TemporaryDirectory())
            vm = self.make_vm(root, """r := $TX_RATE[1]
n := $IPERIOD
OPEN FILE f ('diagnostic.txt', 'w')
WRITE f (r, ', ', n, NL)
FOR i := 1 TO 5 DO
    WRITE f ('FILTER[1,', i, ']: ', $DYN_FILTER2[1,i], NL)
ENDFOR
WRITE f ($DYN_MODEL[10], ', ', $MTR_SPD_LIM[1], ', ', $DYN_GAIN, ', ', $TOOL_MASS, ', ', $JERK[1], NL)
CLOSE FILE f""", "VAR\nr : REAL\nn : INTEGER\nf : INTEGER\ni : INTEGER")
            for i in range(1,12):
                self.tick(vm, i*.001)
                if vm.finished: break
            self.assertTrue(vm.finished)
            self.assertEqual((vm.logs.directory/"diagnostic.txt").read_text().splitlines(),
                             ["N/A, N/A"]+[f"FILTER[1,{i}]: N/A" for i in range(1,6)]+["N/A, N/A, N/A, N/A, N/A"])
            self.assertEqual(len([s for s in self.messages if "N/A" in s]),1)
            vm.logs.telemetry.finish(completed=True, reason="test", pdl_files=vm.logs.file_stats)
            meta=json.loads((vm.logs.telemetry.directory/"run.json").read_text())
            self.assertIn("$DYN_FILTER2[1,5]",meta["unavailable_controller_parameters"])
            self.assertEqual(len(meta["unavailable_controller_parameters"]),12)

    def test_timer_uses_physical_time_and_can_reset(self):
        with self.subTest():
            root = self.enterContext(tempfile.TemporaryDirectory())
            vm=self.make_vm(root, """$TIMER[1] := 0
WRITE ($TIMER[1], NL)
DELAY(1)
WRITE ($TIMER[1], NL)
$TIMER[1] := 0
WRITE ($TIMER[1], NL)
DELAY(1)
WRITE ($TIMER[1], NL)""")
            self.tick(vm, .100)
            # Clock is supplied by the physics trace, not dt or wall time.
            self.tick(vm, .107)
            self.tick(vm, .108)
            self.assertTrue(vm.finished)
            self.assertEqual(self.messages, ["0\n", "7\n", "0\n", "1\n"])

    def test_unsupported_parameters_do_not_become_numeric_commands(self):
        for body in ("r := $IPERIOD\nr := r + 1", "IF $TOOL_MASS THEN\nWRITE ('bad')\nENDIF",
                     "IF $DYN_GAIN = 0 THEN\nWRITE ('bad')\nENDIF",
                     "$DYN_FILTER2[1,1] := 0", "$TOOL_MASS := 0",
                     "WRITE ($DYN_FILTER2[1])", "WRITE ($DYN_FILTER2[1,0])",
                     "WRITE ($DYN_FILTER2[2,1])", "$TIMER[2] := 0", "$TIMER[1] := 10"):
            with self.subTest(body=body):
                root = self.enterContext(tempfile.TemporaryDirectory())
                vm=self.make_vm(root, body,"VAR\nr : REAL")
                with self.assertRaises(PdlError):
                    self.tick(vm, .001)

    def test_clock_cannot_reverse(self):
        with self.subTest():
            root = self.enterContext(tempfile.TemporaryDirectory())
            vm=self.make_vm(root, "$TIMER[1] := 0\nDELAY(100)")
            self.tick(vm, .010)
            with self.assertRaisesRegex(PdlError, "TIMER"):
                self.tick(vm, .009)


if __name__ == "__main__":
    unittest.main()
