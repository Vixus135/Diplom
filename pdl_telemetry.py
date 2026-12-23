"""Trace actual local simulator feedback and PDL WRITE events separately.

No robot I/O. Call record_step only *after* a successful MuJoCo physics step.
The PDL program still writes its own original-format files in the parent folder.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
from datetime import datetime, timezone
from motor_current import model_metadata

AXES = ("J1", "J2", "J3", "J4")
POS_UNITS = ("deg", "deg", "mm", "deg")
SPEED_UNITS = ("deg_s", "deg_s", "mm_s", "deg_s")
EFFORT_UNITS = ("Nm", "Nm", "N", "Nm")
PHYSICS_FIELDS = [
    "sample_id", "simulation_time_s", "pdl_cycle", "pdl_sample_count",
    "pdl_line", "phase", "gen_override_pct", "program_override_pct",
]
for axis, pos, speed, effort in zip(AXES, POS_UNITS, SPEED_UNITS, EFFORT_UNITS):
    PHYSICS_FIELDS += [
        f"{axis}_actual_{pos}", f"{axis}_target_{pos}", f"{axis}_velocity_{speed}",
        f"{axis}_current_est_A", f"{axis}_current_signed_est_A", f"{axis}_effort_{effort}", f"{axis}_temperature_est_C",
    ]
WRITE_FIELDS = [
    "write_id", "physics_sample_id", "simulation_time_s", "pdl_line",
    "pdl_cycle", "pdl_sample_count", "file", "text",
]


class RunTelemetry:
    """One trace per PDL run; unobserved values stay empty, not zero."""
    def __init__(self, directory, program_name, source, nominal_dt):
        self.directory = Path(directory) / "telemetry"
        self.directory.mkdir(exist_ok=False)
        self.samples, self.writes, self.time_s = 0, 0, 0.
        self._closed = False
        self._physics = None
        self._writes = None
        self.meta = {
            "program": program_name, "source_sha256": hashlib.sha256(source.encode("utf-8")).hexdigest(),
            "start_utc": datetime.now(timezone.utc).isoformat(),
            "source": "MuJoCo simulation, not physical robot",
            "current": "current_est_A is nonnegative heat/power proxy; current_signed_est_A is signed PDL hybrid kinematics/effort estimate",
            "current_model": model_metadata(),
            "schema_version": 2,
            "temperature": "thermal model estimate, not sensor",
            "time_base": "elapsed successful MuJoCo steps; HOLD excluded",
            "nominal_step_s": nominal_dt, "status": "RUNNING",
        }
        try:
            self._physics = (self.directory / "simulation_telemetry.csv").open("x", encoding="utf-8", newline="")
            self._writes = (self.directory / "pdl_writes.csv").open("x", encoding="utf-8", newline="")
            self._physics_writer = csv.writer(self._physics)
            self._write_writer = csv.writer(self._writes)
            self._physics_writer.writerow(PHYSICS_FIELDS)
            self._write_writer.writerow(WRITE_FIELDS)
            self._physics.flush()
            self._writes.flush()
            self._metadata()
        except BaseException:
            self._close_streams()
            raise

    def _metadata(self):
        path = self.directory / "run.json"
        tmp = self.directory / "run.json.tmp"
        tmp.write_text(json.dumps(self.meta, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(path)

    def record_step(self, *, dt, actual, target, velocity, current, effort,
                    temperature, signed_current, cycle, pdl_sample, line, phase, gen_override,
                    program_override):
        if self._closed:
            raise RuntimeError("trace closed")
        groups = [tuple(group) for group in (actual, target, velocity, current, signed_current, effort, temperature)]
        if (not math.isfinite(dt) or dt <= 0 or any(len(group) != 4 for group in groups)
                or any(not math.isfinite(float(x)) for group in groups for x in group)):
            raise ValueError("нет полного конечного кадра MuJoCo")
        if self.samples >= 1_000_000:
            raise ValueError("достигнут лимит телеметрии (1 млн физических кадров)")
        next_id, next_time = self.samples + 1, self.time_s + dt
        row = [next_id, f"{next_time:.9f}", cycle, pdl_sample, line, phase, gen_override, program_override]
        for values in zip(*groups):
            row += [format(float(v), ".12g") for v in values]
        self._physics_writer.writerow(row)
        self._physics.flush()
        self.samples, self.time_s = next_id, next_time

    def record_write(self, filename, text, context):
        if self._closed:
            raise RuntimeError("trace closed")
        # No successful physics step yet: WRITE (e.g. header) has no feedback sample.
        sample = self.samples or None
        stamp = f"{self.time_s:.9f}" if sample is not None else None
        self._write_writer.writerow([
            self.writes+1, sample, stamp, context.get("line"), context.get("cycle"),
            context.get("sample_count"), filename, text,
        ])
        self._writes.flush()
        self.writes += 1

    def _close_streams(self):
        for stream in (self._physics, self._writes):
            if stream is not None and not stream.closed:
                stream.close()

    def finish(self, *, completed, reason, pdl_files):
        if self._closed:
            return
        self._closed = True
        self.meta.update({
            "status": "COMPLETED" if completed else "STOPPED_OR_ERROR",
            "reason": str(reason), "stop_utc": datetime.now(timezone.utc).isoformat(),
            "physics_samples": self.samples, "pdl_writes": self.writes,
            "simulation_time_s": round(self.time_s, 9), "pdl_files": pdl_files,
        })
        try:
            self._metadata()
        finally:
            self._close_streams()
