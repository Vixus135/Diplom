import ctypes
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time
import unittest

from comau_telemetry import (
    Calibration, AxisCalibration, Frame, ProtocolError, TelemetryGate,
    UDPReceiver, encode, decode, FRAME_SIZE, MAGIC, MASK32, MOCK,
    MODULE_OK, VALID_FLAGS, LINK_OK, SAMPLE_VALID, JOINT_NAMES,
    load_real_calibration,
)

RAW = (100_000, -200_000, 80_000, 400_000)
SOURCE = "11.1.48.51"
ROOT = Path(__file__).resolve().parents[1]


def packet(seq=0, flags=VALID_FLAGS | MOCK, session=17, raw=RAW):
    return encode(Frame(session, seq, flags, raw))


class CodecTest(unittest.TestCase):
    def test_exact_bytes_and_roundtrip(self):
        frame = Frame(0x12345678, 0xFFFFFFFF, VALID_FLAGS,
                      (-2147483648, -1, 0, 2147483647))
        data = encode(frame)
        self.assertEqual(len(data), 32)
        self.assertEqual(data.hex(),
            "524254310107000012345678ffffffff80000000ffffffff000000007fffffff")
        self.assertEqual(decode(data), frame)

    def test_bad_packet_fields(self):
        valid = packet()
        for bad in (valid[:-1], valid + b"x", b"BAD!" + valid[4:],
                    valid[:4] + b"\x02" + valid[5:],
                    valid[:5] + b"\x80" + valid[6:],
                    valid[:6] + b"\x01" + valid[7:],
                    valid[:8] + bytes(4) + valid[12:]):
            with self.subTest(bad=bad), self.assertRaises(ProtocolError):
                decode(bad)

    def test_bad_encode(self):
        for frame in (Frame(0, 0, 0, RAW), Frame(17, -1, 0, RAW),
                      Frame(17, 0, 16, RAW), Frame(17, 0, 0, (1, 2, 3)),
                      Frame(17, 0, 0, (1, 2, 3, 2**31)),
                      Frame(17, 0, 0, (True, 2, 3, 4))):
            with self.subTest(frame=frame), self.assertRaises(ProtocolError):
                encode(frame)


class GateTest(unittest.TestCase):
    def make(self):
        return TelemetryGate(mock=True, expected_ip="127.0.0.1")

    def test_mock_si_and_quality(self):
        gate = self.make()
        accepted, pos = gate.ingest(packet(), "127.0.0.1", 10.)
        self.assertTrue(accepted)
        for actual, expected in zip(pos, (0.1, -0.2, 0.08, 0.4)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(gate.status(10.)["state"], "VALID")
        self.assertEqual(gate.status(10.6)["state"], "STALE")
        self.assertEqual(gate.status(12.1)["state"], "DISCONNECTED")

    def test_each_quality_flag_blocks_publication(self):
        for bit in (LINK_OK, MODULE_OK, SAMPLE_VALID):
            gate = self.make()
            accepted, pos = gate.ingest(packet(flags=(VALID_FLAGS | MOCK) & ~bit),
                                        "127.0.0.1", 5.)
            self.assertTrue(accepted)
            self.assertIsNone(pos)
            self.assertEqual(gate.status(5.)["state"], "INVALID")

    def test_wrong_peer_and_duplicate_do_not_refresh(self):
        gate = self.make()
        self.assertEqual(gate.ingest(packet(1), "127.0.0.2", 1.), (False, None))
        self.assertIsNone(gate.last_packet_s)
        gate.ingest(packet(10), "127.0.0.1", 2.)
        self.assertEqual(gate.ingest(packet(10), "127.0.0.1", 3.), (False, None))
        self.assertEqual(gate.ingest(packet(9), "127.0.0.1", 4.), (False, None))
        self.assertEqual(gate.last_packet_s, 2.)

    def test_wrap_and_session_change(self):
        gate = self.make()
        self.assertIsNotNone(gate.ingest(packet(MASK32), "127.0.0.1", 1.)[1])
        self.assertIsNotNone(gate.ingest(packet(0), "127.0.0.1", 2.)[1])
        self.assertIsNone(gate.ingest(packet(1, session=18), "127.0.0.1", 3.)[1])
        self.assertEqual(gate.status(3.)["state"], "SESSION_CHANGED")
        self.assertIsNone(gate.ingest(packet(1, session=17), "127.0.0.1", 3.1)[1])

    def test_real_gate_without_calibration_and_mock_isolation(self):
        gate = TelemetryGate(mock=False, expected_ip=SOURCE)
        self.assertIsNone(gate.ingest(packet(), SOURCE, 1.)[1])
        self.assertIsNone(gate.session)
        self.assertIsNone(gate.ingest(packet(flags=VALID_FLAGS), SOURCE, 2.)[1])
        self.assertEqual(gate.status(2.)["state"], "RAW_ONLY")

    def test_bad_range_and_invalid_new_frame(self):
        gate = self.make()
        self.assertIsNone(gate.ingest(packet(raw=(0, 0, 200_000, 0)),
                                      "127.0.0.1", 1.)[1])
        self.assertIsNotNone(gate.ingest(packet(1), "127.0.0.1", 2.)[1])
        self.assertIsNone(gate.ingest(packet(2, flags=MOCK), "127.0.0.1", 3.)[1])
        self.assertEqual(gate.status(3.)["state"], "INVALID")
        self.assertEqual(gate.last_valid_s, 2.)

    def test_real_calibration_conversion_and_signed_scale(self):
        cal = Calibration(tuple(AxisCalibration(5, -0.001 if i == 2 else 0.001,
                                                -1000., 1000.) for i in range(4)))
        gate = TelemetryGate(mock=False, expected_ip=SOURCE, calibration=cal)
        pos = gate.ingest(packet(flags=VALID_FLAGS, raw=(5, 6, 8, 3)), SOURCE, 1.)[1]
        self.assertEqual(pos, (0., 0.001, -0.003, -0.002))

    def test_calibration_template_rejected(self):
        with self.assertRaises(ProtocolError):
            load_real_calibration(ROOT / "config/comau_calibration.template.json")

    def test_calibration_requires_evidence_order_units(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "cal.json"
            data = {"verified": True, "evidence": "synthetic unit test only",
                    "axes": [{"name": n, "unit": "m" if i == 2 else "rad",
                              "raw_zero": 0, "si_per_count": 0.001,
                              "minimum_si": -2., "maximum_si": 2.}
                             for i, n in enumerate(JOINT_NAMES)]}
            def write():
                path.write_text(json.dumps(data), encoding="utf-8")
            write()
            self.assertEqual(len(load_real_calibration(path).axes), 4)
            data["axes"][2]["unit"] = "rad"
            write()
            with self.assertRaises(ProtocolError):
                load_real_calibration(path)
            data["axes"][2]["unit"] = "m"
            data["evidence"] = ""
            write()
            with self.assertRaises(ProtocolError):
                load_real_calibration(path)

    def test_no_nonfinite_calibration(self):
        for scale in (math.inf, math.nan, 0., True):
            with self.assertRaises(ProtocolError):
                AxisCalibration(0, scale, -1., 1.)


class LoopbackTest(unittest.TestCase):
    def test_actual_datagrams_and_no_replay(self):
        gate = TelemetryGate(mock=True, expected_ip="127.0.0.1")
        rx = UDPReceiver("127.0.0.1", 0, gate)
        self.addCleanup(rx.close)
        dst = rx.socket.getsockname()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            tx.sendto(packet(1), dst)
            for _ in range(50):
                p = rx.poll()
                if p is not None:
                    break
                time.sleep(0.01)
            self.assertIsNotNone(p)
            self.assertIsNone(rx.poll())
            tx.sendto(packet(2), dst)
            tx.sendto(packet(3, flags=MOCK), dst)
            time.sleep(0.02)
            self.assertIsNone(rx.poll())
            self.assertEqual(gate.state, "INVALID")

    def test_mock_cannot_bind_any_or_lan(self):
        gate = TelemetryGate(mock=True, expected_ip="127.0.0.1")
        for ip in ("0.0.0.0", "127.0.0.2", "11.1.48.230"):
            with self.assertRaises(ValueError):
                UDPReceiver(ip, 0, gate)


@unittest.skipUnless(os.name == "posix" and shutil.which("cc"), "C compiler unavailable")
class CInteropTest(unittest.TestCase):
    def test_c_encoder_matches_python(self):
        with tempfile.TemporaryDirectory() as d:
            lib = Path(d) / "libframe.so"
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                            "-shared", "-fPIC",
                            str(ROOT / "plc_bridge/br_telemetry_frame.c"),
                            "-o", str(lib)], check=True)
            codec = ctypes.CDLL(str(lib)).br_tel_encode
            codec.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint32,
                              ctypes.c_uint32, ctypes.c_uint8,
                              ctypes.POINTER(ctypes.c_int32)]
            codec.restype = ctypes.c_int
            out = (ctypes.c_uint8 * FRAME_SIZE)()
            raw = (-2147483648, -1, 0, 2147483647)
            values = (ctypes.c_int32 * 4)(*raw)
            self.assertEqual(codec(out, 17, MASK32, VALID_FLAGS, values), 1)
            self.assertEqual(bytes(out), encode(Frame(17, MASK32, VALID_FLAGS, raw)))
            self.assertEqual(codec(out, 17, 0, MOCK, values), 0)
            self.assertEqual(codec(out, 0, 0, 0, values), 0)


if __name__ == "__main__":
    unittest.main()
