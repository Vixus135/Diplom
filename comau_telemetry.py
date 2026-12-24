"""Versioned, receive-only COMAU/B&R UDP telemetry contract.

No ROS dependency, no socket writes. RBT2/RBT3 observe both process images, never commands them.
"""
from __future__ import annotations

from dataclasses import dataclass
import ipaddress
import json
import math
import socket
import struct
import time
from pathlib import Path

PORT = 12052
MAGIC = b"RBT1"
VERSION = 1
LINK_OK = 1
MODULE_OK = 2
SAMPLE_VALID = 4
MOCK = 8
KNOWN_FLAGS = LINK_OK | MODULE_OK | SAMPLE_VALID | MOCK
VALID_FLAGS = LINK_OK | MODULE_OK | SAMPLE_VALID
WIRE = struct.Struct("!4sBBHII4i")
FRAME_SIZE = WIRE.size
FULL_MAGIC = b"RBT2"
FULL_VERSION = 2
FULL_HEADER = struct.Struct("!4sBBHII")
PDO_IMAGE = struct.Struct("!B15i3B")
FULL_FRAME_SIZE = FULL_HEADER.size + 2 * PDO_IMAGE.size
FULL_FLAGS = LINK_OK | MODULE_OK | MOCK
DIAG_MAGIC = b"RBT3"
DIAG_VERSION = 3
DIAG_TAIL = struct.Struct("!BBHII")
DIAG_FRAME_SIZE = FULL_FRAME_SIZE + DIAG_TAIL.size
JOINT_NAMES = ("joint_a1", "joint_a2", "joint_a3", "joint_a4")
STALE_S = 0.5
DISCONNECTED_S = 2.0
MASK32 = 0xFFFFFFFF


class ProtocolError(ValueError):
    pass


def _integer(value, lo, hi, label):
    if type(value) is not int or not lo <= value <= hi:
        raise ProtocolError(f"{label} out of range")
    return value


@dataclass(frozen=True)
class PdoImages:
    plc_to_comau: tuple[int, ...]
    comau_to_plc: tuple[int, ...]

    def as_dict(self):
        return {
            "plc_to_comau": {f"0x{0x2001+i:04X}": v for i, v in enumerate(self.plc_to_comau)},
            "comau_to_plc": {f"0x{0x2014+i:04X}": v for i, v in enumerate(self.comau_to_plc)},
        }


@dataclass(frozen=True)
class BusDiagnostics:
    mapping_mask: int
    values_mask: int
    failed_cycle_count: int
    task_scans: int

    def validate(self, flags):
        _integer(self.mapping_mask, 0, 31, "diagnostic mapping mask")
        _integer(self.values_mask, 0, 15, "diagnostic value mask")
        _integer(self.failed_cycle_count, 0, MASK32, "failed cycle count")
        _integer(self.task_scans, 0, MASK32, "task scans")
        if (self.values_mask & ~self.mapping_mask or
                (self.values_mask & 3) != (flags & 3) or
                (not self.mapping_mask & 16 and self.failed_cycle_count)):
            raise ProtocolError("inconsistent diagnostic mapping, values or flags")

    def as_dict(self):
        names = ("link_ok", "module_ok", "cycle_ok", "sync_ok")
        return {
            **{name: (bool(self.values_mask & (1 << i)) if self.mapping_mask & (1 << i) else None)
               for i, name in enumerate(names)},
            "failed_cycle_count": self.failed_cycle_count if self.mapping_mask & 16 else None,
            "task_scans": self.task_scans,
            "mapping_mask": self.mapping_mask,
            "mapping_only_not_hardware_validated": True,
        }


@dataclass(frozen=True)
class Frame:
    session: int
    sequence: int
    flags: int
    raw: tuple[int, int, int, int]
    pdo: PdoImages | None = None
    diagnostics: BusDiagnostics | None = None

    @property
    def valid(self) -> bool:
        return self.pdo is None and (self.flags & VALID_FLAGS) == VALID_FLAGS

    @property
    def is_mock(self) -> bool:
        return bool(self.flags & MOCK)


def encode(frame: Frame) -> bytes:
    if frame.pdo is not None:
        return encode_full(frame)
    if frame.diagnostics is not None:
        raise ProtocolError("bus diagnostics require a full PDO frame")
    _integer(frame.session, 1, MASK32, "session")
    _integer(frame.sequence, 0, MASK32, "sequence")
    _integer(frame.flags, 0, KNOWN_FLAGS, "flags")
    if len(frame.raw) != 4:
        raise ProtocolError("expected four DINTs")
    for value in frame.raw:
        _integer(value, -(1 << 31), (1 << 31) - 1, "raw DINT")
    return WIRE.pack(MAGIC, VERSION, frame.flags, 0, frame.session,
                     frame.sequence, *frame.raw)


def encode_full(frame: Frame) -> bytes:
    # Offline codec only. No PLC sender/command interface.
    _integer(frame.session, 1, MASK32, "session")
    _integer(frame.sequence, 0, MASK32, "sequence")
    _integer(frame.flags, 0, KNOWN_FLAGS, "flags")
    if frame.pdo is None or frame.flags & ~FULL_FLAGS:
        raise ProtocolError("RBT2/RBT3 are diagnostic only; sample_valid prohibited")
    images = (frame.pdo.plc_to_comau, frame.pdo.comau_to_plc)
    for image in images:
        if len(image) != 19:
            raise ProtocolError("expected 19 entries per PDO image")
        for i, value in enumerate(image):
            lo, hi = (0, 255) if i == 0 or i >= 16 else (-(1 << 31), (1 << 31) - 1)
            _integer(value, lo, hi, f"PDO[{i}]")
    if tuple(frame.raw) != tuple(images[1][7:11]):
        raise ProtocolError("raw J1..J4 must match 0x201B..0x201E")
    magic, version, tail = FULL_MAGIC, FULL_VERSION, b""
    if frame.diagnostics is not None:
        d = frame.diagnostics
        d.validate(frame.flags)
        magic, version = DIAG_MAGIC, DIAG_VERSION
        tail = DIAG_TAIL.pack(d.mapping_mask, d.values_mask, 0, d.failed_cycle_count, d.task_scans)
    return (FULL_HEADER.pack(magic, version, frame.flags, 0,
                            frame.session, frame.sequence)
            + b"".join(PDO_IMAGE.pack(*v) for v in images) + tail)


def decode_full(payload: bytes) -> Frame:
    is_diag = payload[:4] == DIAG_MAGIC
    expected_size = DIAG_FRAME_SIZE if is_diag else FULL_FRAME_SIZE
    if len(payload) != expected_size:
        raise ProtocolError(f"expected {expected_size} bytes")
    magic, version, flags, reserved, session, sequence = FULL_HEADER.unpack_from(payload)
    expected_magic, expected_version = (DIAG_MAGIC, DIAG_VERSION) if is_diag else (FULL_MAGIC, FULL_VERSION)
    if magic != expected_magic or version != expected_version or reserved or not session or flags & ~FULL_FLAGS:
        raise ProtocolError("invalid full PDO header or diagnostic flags")
    tx = PDO_IMAGE.unpack_from(payload, FULL_HEADER.size)
    rx = PDO_IMAGE.unpack_from(payload, FULL_HEADER.size + PDO_IMAGE.size)
    diagnostics = None
    if is_diag:
        mapping, values, reserved, failed, scans = DIAG_TAIL.unpack_from(payload, FULL_FRAME_SIZE)
        if reserved:
            raise ProtocolError("nonzero diagnostic reserved field")
        diagnostics = BusDiagnostics(mapping, values, failed, scans)
        diagnostics.validate(flags)
    return Frame(session, sequence, flags, tuple(rx[7:11]), PdoImages(tx, rx), diagnostics)


def decode(payload: bytes) -> Frame:
    if payload[:4] in (FULL_MAGIC, DIAG_MAGIC):
        return decode_full(payload)
    if len(payload) != FRAME_SIZE:
        raise ProtocolError(f"expected {FRAME_SIZE} bytes")
    magic, version, flags, reserved, session, sequence, *raw = WIRE.unpack(payload)
    if magic != MAGIC or version != VERSION:
        raise ProtocolError("unsupported magic/version")
    if reserved or flags & ~KNOWN_FLAGS or session == 0:
        raise ProtocolError("invalid reserved field, flags or session")
    return Frame(session, sequence, flags, tuple(raw))


@dataclass(frozen=True)
class AxisCalibration:
    raw_zero: int
    si_per_count: float
    minimum_si: float
    maximum_si: float

    def __post_init__(self):
        _integer(self.raw_zero, -(1 << 31), (1 << 31) - 1, "raw_zero")
        values = (self.si_per_count, self.minimum_si, self.maximum_si)
        if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
            raise ProtocolError("non-finite or non-numeric calibration")
        if self.si_per_count == 0 or self.minimum_si >= self.maximum_si:
            raise ProtocolError("invalid scale or bounds")

    def convert(self, raw):
        value = (raw - self.raw_zero) * self.si_per_count
        if not math.isfinite(value) or not self.minimum_si <= value <= self.maximum_si:
            raise ProtocolError("position outside configured read-only validation bounds")
        return value


@dataclass(frozen=True)
class Calibration:
    axes: tuple[AxisCalibration, ...]

    def __post_init__(self):
        if len(self.axes) != 4:
            raise ProtocolError("four calibrated axes required")

    def convert(self, raw):
        if len(raw) != 4:
            raise ProtocolError("four DINTs required")
        return tuple(axis.convert(v) for axis, v in zip(self.axes, raw))


def load_real_calibration(path: str | Path) -> Calibration:
    """No built-in physical scale. Require explicit human-verified evidence."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("verified") is not True:
        raise ProtocolError("physical calibration is not verified")
    evidence = data.get("evidence")
    if not isinstance(evidence, str) or not evidence.strip():
        raise ProtocolError("record the TP5/PDL verification evidence")
    axes = data.get("axes")
    if not isinstance(axes, list) or len(axes) != 4:
        raise ProtocolError("four axis records required")
    result = []
    for name, row in zip(JOINT_NAMES, axes):
        if not isinstance(row, dict) or row.get("name") != name:
            raise ProtocolError("axes must be ordered joint_a1..joint_a4")
        unit = "m" if name == "joint_a3" else "rad"
        if row.get("unit") != unit:
            raise ProtocolError(f"{name} must use {unit}")
        try:
            result.append(AxisCalibration(row["raw_zero"], row["si_per_count"],
                                          row["minimum_si"], row["maximum_si"]))
        except KeyError as exc:
            raise ProtocolError(f"missing calibration field: {exc}") from exc
    return Calibration(tuple(result))


# ONLY the synthetic test generator uses micro-SI counts.
MOCK_CALIBRATION = Calibration((
    AxisCalibration(0, 1e-6, -2.303, 2.303),
    AxisCalibration(0, 1e-6, -2.618, 2.618),
    AxisCalibration(0, 1e-6, -0.05, 0.15),
    AxisCalibration(0, 1e-6, -47.124, 47.124),
))


class TelemetryGate:
    """Pin one producer session; reject duplicates/reordered frames.

    Arrival time is monotonic. No guarantee of source timestamps or safety.
    Restart the receiver intentionally after a producer session changes.
    """

    def __init__(self, *, mock: bool, expected_ip: str,
                 calibration: Calibration | None = None):
        self.mock = mock
        self.expected_ip = str(ipaddress.IPv4Address(expected_ip))
        if mock and self.expected_ip != "127.0.0.1":
            raise ValueError("mock only accepts loopback")
        if mock and calibration is not None:
            raise ValueError("mock uses its own synthetic calibration")
        self.calibration = MOCK_CALIBRATION if mock else calibration
        self.session = None
        self.session_changed = False
        self.sequence = None
        self.latest = None
        self.last_packet_s = None
        self.last_valid_s = None
        self.state = "WAITING"
        self.detail = "no accepted packet"
        self.rejected = 0

    def ingest(self, payload: bytes, source_ip: str, now: float):
        """Return (is_new_observation, positions_or_none).

        Invalid observations never publish positions. Duplicates, wrong IPs
        and old sequences cannot refresh the arrival timestamp.
        """
        if source_ip != self.expected_ip:
            self.rejected += 1
            return False, None
        try:
            frame = decode(payload)
        except ProtocolError as exc:
            self.rejected += 1
            self.state, self.detail = "INVALID", str(exc)
            return True, None
        if frame.is_mock != self.mock:
            self.rejected += 1
            self.state, self.detail = "INVALID", "mock/real source mismatch"
            return True, None
        if self.session_changed:
            self.rejected += 1
            self.state, self.detail = "SESSION_CHANGED", "restart receiver after checking producer"
            return True, None
        if self.session is None:
            self.session = frame.session
        elif frame.session != self.session:
            self.session_changed = True
            self.rejected += 1
            self.state, self.detail = "SESSION_CHANGED", "restart receiver after checking producer"
            return True, None
        if self.sequence is not None:
            delta = (frame.sequence - self.sequence) & MASK32
            if delta == 0 or delta >= (1 << 31):
                self.rejected += 1
                return False, None
        self.sequence = frame.sequence
        self.latest = frame
        self.last_packet_s = now
        if frame.pdo is not None:
            self.state, self.detail = "PDO_DIAGNOSTIC", "raw process images only; COMAU producer/units not verified"
            return True, None
        if not frame.valid:
            self.state, self.detail = "INVALID", "LinkOk/ModuleOk/sample_valid not all true"
            return True, None
        if self.calibration is None:
            self.state, self.detail = "RAW_ONLY", "physical calibration not supplied"
            return True, None
        try:
            positions = self.calibration.convert(frame.raw)
        except ProtocolError as exc:
            self.state, self.detail = "INVALID", str(exc)
            return True, None
        self.last_valid_s = now
        self.state, self.detail = "VALID", "received new calibrated sample"
        return True, positions

    def status(self, now: float) -> dict:
        age = None if self.last_packet_s is None else max(0.0, now - self.last_packet_s)
        valid_age = None if self.last_valid_s is None else max(0.0, now - self.last_valid_s)
        state, detail = self.state, self.detail
        if age is not None and age > DISCONNECTED_S:
            state, detail = "DISCONNECTED", "no accepted packet for more than 2 s"
        elif age is not None and age > STALE_S and state in ("VALID", "RAW_ONLY", "PDO_DIAGNOSTIC"):
            state, detail = "STALE", "no accepted packet for more than 0.5 s"
        frame = self.latest
        diagnostics = frame.diagnostics.as_dict() if frame and frame.diagnostics else None
        return {
            "source": "MOCK" if self.mock else "PLC",
            "state": state,
            "detail": detail,
            "session": self.session,
            "sequence": self.sequence,
            "packet_age_s": age,
            "valid_sample_age_s": valid_age,
            "link_ok": diagnostics["link_ok"] if diagnostics is not None else (bool(frame.flags & LINK_OK) if frame else None),
            "module_ok": diagnostics["module_ok"] if diagnostics is not None else (bool(frame.flags & MODULE_OK) if frame else None),
            "bus_diagnostics": diagnostics,
            "sample_valid": bool(frame.flags & SAMPLE_VALID) if frame else None,
            "raw": list(frame.raw) if frame else None,
            "pdo": frame.pdo.as_dict() if frame and frame.pdo is not None else None,
            "pdo_diagnostic_only": bool(frame and frame.pdo is not None),
            "rejected": self.rejected,
        }


class UDPReceiver:
    """Non-blocking datagram reader: never sends to PLC."""

    def __init__(self, bind_ip: str, port: int, gate: TelemetryGate):
        address = ipaddress.IPv4Address(bind_ip)
        if address.is_unspecified or address.is_multicast:
            raise ValueError("bind to a specific local NIC address")
        if gate.mock and str(address) != "127.0.0.1":
            raise ValueError("mock must bind loopback")
        if not gate.mock and address.is_loopback:
            raise ValueError("real receiver must bind an explicitly selected non-loopback NIC")
        self.gate = gate
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind((str(address), port))
            self.socket.setblocking(False)
        except OSError:
            self.socket.close()
            raise

    def poll(self):
        # Coalesce observations: if a newer invalid one arrives, suppress the
        # previous valid packet from this poll. Never republish cached values.
        positions = None
        for _ in range(64):
            try:
                payload, (ip, _port) = self.socket.recvfrom(65535)
            except BlockingIOError:
                return positions
            accepted, candidate = self.gate.ingest(payload, ip, time.monotonic())
            if accepted:
                positions = candidate
        # Backlog may contain a newer invalid observation. Do not publish a
        # sample from an incomplete batch.
        self.gate.state, self.gate.detail = "INVALID", "receive backlog; publication suppressed"
        return None

    def close(self):
        self.socket.close()
