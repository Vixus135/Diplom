"""Host C lifecycle tests; no B&R runtime or physical network access."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from comau_telemetry import decode, TelemetryGate, VALID_FLAGS

ROOT = Path(__file__).resolve().parents[1]
PROGRAM = ROOT / "plc_bridge" / "automation_studio" / "Telemetry"
STUB = ROOT / "tests" / "plc_sender_stub"


@unittest.skipUnless(shutil.which("cc"), "host C compiler not installed")
class PlcSenderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.binary = Path(cls.tmp.name) / "sender_test"
        subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-D_DEFAULT_INCLUDES", "-I", str(STUB),
                        str(PROGRAM / "Main.c"), str(PROGRAM / "br_telemetry_frame.c"),
                        str(STUB / "harness.c"), "-o", str(cls.binary)], check=True)

    def run_scenario(self, n):
        return subprocess.check_output([str(self.binary), str(n)], text=True).strip()

    def test_wire_interop_and_invalid_source_gate(self):
        data = bytes.fromhex(self.run_scenario(1))
        frame = decode(data)
        self.assertEqual(frame.session, 0x12345678)
        self.assertEqual(frame.sequence, 0)
        self.assertEqual(frame.flags, 3)
        self.assertEqual(frame.raw, (-2147483648, -1, 0, 2147483647))
        self.assertFalse(frame.valid)
        self.assertNotEqual(frame.flags, VALID_FLAGS)
        gate = TelemetryGate(mock=False, expected_ip="11.1.48.51")
        accepted, position = gate.ingest(data, "11.1.48.51", 1.)
        self.assertTrue(accepted)
        self.assertIsNone(position)
        self.assertEqual(gate.status(1.)["raw"], list(frame.raw))
        self.assertEqual(gate.status(1.)["state"], "INVALID")

    def test_invalid_configuration(self):
        self.run_scenario(2)

    def test_busy_buffer_stop_and_session(self):
        self.run_scenario(3)

    def test_send_errors_and_short_send(self):
        self.run_scenario(4)

    def test_failed_close_locks_sender(self):
        self.run_scenario(5)

    def test_busy_timeout_no_new_send(self):
        self.run_scenario(6)

    def test_failed_open(self):
        self.run_scenario(7)

    def test_stop_before_send(self):
        self.run_scenario(8)


if __name__ == "__main__":
    unittest.main()
