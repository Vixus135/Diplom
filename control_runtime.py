"""Control-mode boundary for the COMAU digital twin.

The module is intentionally independent of PyQt5 and ROS 2.  It provides a
thread-safe command arbiter for the UI and a read-only ROS 2 state worker when
rclpy is available in the Pixi environment.  No physical command publisher is
created by default.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import os
import threading
import time
from typing import Callable, Iterable, Optional, Sequence


class OperatingMode(str, Enum):
    SIMULATION = "simulation"
    REAL_READ_ONLY = "real_read_only"
    REAL_SUPERVISED = "real_supervised"
    REAL_LIVE_SYNC = "real_live_sync"
    # Compatibility name retained for future validated transport work.
    REAL_COMMAND = "real_command"


@dataclass(frozen=True)
class JointStateSnapshot:
    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]
    stamp_s: float
    received_s: float = 0.0


JOINT_NAMES = ("J1", "J2", "J3", "J4")
REAL_STATE_TOPIC = "/joint_states"
MOCK_STATE_TOPIC = "/comau/mock_joint_states"


def state_topic_from_environment() -> str:
    """Mock telemetry is opt-in and never shares the physical topic."""
    return MOCK_STATE_TOPIC if os.environ.get("COMAU_MOCK_TELEMETRY") == "1" else REAL_STATE_TOPIC


def normalize_joint_state(names, positions, velocities=(), efforts=(), *,
                          stamp_s: float, received_s: float) -> JointStateSnapshot:
    """Validate a four-axis ROS JointState and normalize its order, not its units.

    Empty velocity/effort arrays mean unavailable, never measured zero.
    Positions and velocities stay in SI (rad, m, rad/s, m/s).
    """
    aliases = {alias: name for i, name in enumerate(JOINT_NAMES, 1)
               for alias in (name.lower(), f"joint_a{i}", f"joint{i}")}
    raw_names = tuple(names)
    if not raw_names or any(not isinstance(n, str) or not n for n in raw_names):
        raise ValueError("invalid joint names")
    if len(set(raw_names)) != len(raw_names):
        raise ValueError("duplicate joint name")
    size = len(raw_names)
    def values(field, label, required=False):
        result = tuple(float(v) for v in field)
        if len(result) != size and (required or result):
            raise ValueError(f"{label} length does not match joint names")
        if not all(math.isfinite(v) for v in result):
            raise ValueError(f"non-finite {label}")
        return result
    pos = values(positions, "position", True)
    vel = values(velocities, "velocity")
    eff = values(efforts, "effort")
    indices = {}
    for i, name in enumerate(raw_names):
        canonical = aliases.get(name.lower())
        if canonical is not None:
            if canonical in indices:
                raise ValueError(f"duplicate alias for {canonical}")
            indices[canonical] = i
    if set(indices) != set(JOINT_NAMES):
        raise ValueError("incomplete J1…J4")
    if not math.isfinite(stamp_s) or stamp_s < 0 or not math.isfinite(received_s) or received_s < 0:
        raise ValueError("invalid telemetry timestamp")
    def ordered(seq):
        return tuple(seq[indices[n]] for n in JOINT_NAMES) if seq else ()
    return JointStateSnapshot(JOINT_NAMES, ordered(pos), ordered(vel), ordered(eff),
                              stamp_s, received_s)


class CommandArbiter:
    """Single-writer policy shared by the pendant and runtime backends."""

    def __init__(self, joint_names: Iterable[str]):
        self._joint_names = tuple(joint_names)
        self._lock = threading.RLock()
        self._mode = OperatingMode.SIMULATION
        self._servo_on = False
        self._estop = False
        self._owner: Optional[str] = None
        self._targets = {name: 0.0 for name in self._joint_names}

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "mode": self._mode,
                "servo_on": self._servo_on,
                "estop": self._estop,
                "owner": self._owner,
                "targets": dict(self._targets),
            }

    def set_mode(self, mode: OperatingMode, owner: str) -> None:
        with self._lock:
            if (self._servo_on and mode is not OperatingMode.SIMULATION
                    and self._owner not in (None, owner)):
                raise RuntimeError(f"command authority is owned by {self._owner}")
            self._mode = mode
            self._owner = None if mode is OperatingMode.SIMULATION else owner
            if mode is not OperatingMode.REAL_COMMAND:
                self._servo_on = False

    def set_servo(self, enabled: bool, owner: str) -> None:
        with self._lock:
            self._require_owner(owner)
            if enabled and (self._estop or self._mode is not OperatingMode.REAL_COMMAND):
                raise RuntimeError("servo-on requires REAL_COMMAND mode with E-stop reset")
            self._servo_on = bool(enabled)

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._servo_on = False

    def set_targets(self, values: Sequence[float], owner: str) -> tuple[float, ...]:
        with self._lock:
            if self._estop:
                raise RuntimeError("motion rejected: E-stop is active")
            if self._mode is OperatingMode.SIMULATION:
                self._require_owner(owner)
            elif self._mode is OperatingMode.REAL_COMMAND:
                self._require_owner(owner)
                if not self._servo_on:
                    raise RuntimeError("motion rejected: servo is off")
            else:
                raise RuntimeError(
                    f"motion rejected: {self._mode.name} has no validated command transport"
                )
            if len(values) != len(self._joint_names):
                raise ValueError("joint target count does not match the configured robot")
            self._targets = dict(zip(self._joint_names, map(float, values)))
            return tuple(self._targets[name] for name in self._joint_names)

    def _require_owner(self, owner: str) -> None:
        if self._owner not in (None, owner):
            raise RuntimeError(f"command authority is owned by {self._owner}")
        self._owner = owner


class Ros2ReadOnlyWorker:
    """Optional rclpy worker that only subscribes to sensor state."""

    def __init__(self, topic: str = "/joint_states", on_state: Optional[Callable[[JointStateSnapshot], None]] = None):
        self.topic = topic
        self.on_state = on_state
        self._lock = threading.Lock()
        self._latest: Optional[JointStateSnapshot] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self.error: Optional[str] = None
        self.sample_error: Optional[str] = None

    @property
    def latest(self) -> Optional[JointStateSnapshot]:
        with self._lock:
            return self._latest

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        with self._lock:
            self._latest = None
        self.error = None
        self.sample_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="ros2-joint-state", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 2.0) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout_s)
        if self._thread and not self._thread.is_alive():
            self._thread = None

    def _run(self) -> None:
        try:
            self._subscribe()
        except Exception as exc:
            self.error = str(exc)

    def _subscribe(self) -> None:
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.executors import SingleThreadedExecutor
            from sensor_msgs.msg import JointState
        except ImportError as exc:
            self.error = f"ROS 2 read-only worker unavailable: {exc}"
            return

        rclpy.init(args=None)
        node = rclpy.create_node("rebel_s6_joint_state_reader")
        executor = SingleThreadedExecutor()

        def callback(msg: JointState) -> None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            try:
                snapshot = normalize_joint_state(
                    msg.name, msg.position, msg.velocity, msg.effort,
                    stamp_s=stamp, received_s=time.monotonic()
                )
            except (TypeError, ValueError, OverflowError) as exc:
                with self._lock:
                    self._latest = None
                    self.sample_error = str(exc)
                return
            with self._lock:
                self.sample_error = None
                self._latest = snapshot
            if self.on_state:
                self.on_state(snapshot)

        node.create_subscription(JointState, self.topic, callback, qos_profile_sensor_data)
        executor.add_node(node)
        try:
            while rclpy.ok() and not self._stop.is_set():
                executor.spin_once(timeout_sec=0.05)
        finally:
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown()
