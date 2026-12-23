"""Offline COMAU calibration assessment. No sockets, ROS or PLC writes.

A numeric fit is only a candidate, never approval of a physical calibration.
TP5 values must be joint coordinates, not Cartesian TCP values.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import hashlib
import io
import json
import math
from pathlib import Path
import sys

AXES = ("joint_a1", "joint_a2", "joint_a3", "joint_a4")
RAW_COLS = ("raw_j1", "raw_j2", "raw_j3", "raw_j4")
TP5_COLS = ("tp5_j1_deg", "tp5_j2_deg", "tp5_j3_mm", "tp5_j4_deg")
HEADER = ("sample_id", "group", "link_ok", "module_ok", *RAW_COLS,
          *TP5_COLS, "evidence")
DINT_MIN, DINT_MAX = -(1 << 31), (1 << 31) - 1
# Minimum evidence rules for candidate estimation, not safety requirements.
MIN_FIT = 3
MIN_CHECK = 2


class CalibrationError(ValueError):
    pass


@dataclass(frozen=True)
class Sample:
    sample_id: str
    group: str
    raw: tuple[int, ...]
    display: tuple[float, ...]
    evidence: str


def load_samples(data: bytes) -> list[Sample]:
    try:
        # BOM is common when Windows/Excel saves CSV.
        text = data.decode("utf-8-sig")
    except UnicodeError as exc:
        raise CalibrationError("CSV must be UTF-8") from exc
    reader = csv.DictReader(io.StringIO(text, newline=""), strict=True)
    if tuple(reader.fieldnames or ()) != HEADER:
        raise CalibrationError("CSV header does not match the template (comma separator)")
    seen: set[str] = set()
    samples: list[Sample] = []
    for row in reader:
        line = reader.line_num
        try:
            if None in row or any(v is None or not v.strip() for v in row.values()):
                raise CalibrationError("empty or extra field")
            sample_id = row["sample_id"].strip()
            if sample_id in seen:
                raise CalibrationError("duplicate sample_id")
            group = row["group"].strip().lower()
            if group not in {"fit", "check"}:
                raise CalibrationError("group must be fit or check")
            if any(row[key].strip().lower() not in {"true", "1"}
                   for key in ("link_ok", "module_ok")):
                raise CalibrationError("LinkOk and ModuleOk must both be true")
            raw = tuple(int(row[key].strip(), 10) for key in RAW_COLS)
            if any(not DINT_MIN <= v <= DINT_MAX for v in raw):
                raise CalibrationError("raw value outside signed DINT")
            display = tuple(float(row[key].strip()) for key in TP5_COLS)
            # Guard mathematical overflow and obviously malformed input.
            # This is not a range check against mechanical limits.
            if any(not math.isfinite(v) or abs(v) > 1e9 for v in display):
                raise CalibrationError("TP5 value non-finite or invalid magnitude")
            samples.append(Sample(sample_id, group, raw, display,
                                  row["evidence"].strip()))
            seen.add(sample_id)
        except (ValueError, OverflowError) as exc:
            raise CalibrationError(f"CSV line {line}: {exc}") from exc
    if not samples:
        raise CalibrationError("no measurements; fill template with real observations")
    return samples


def fit_axis(samples: list[Sample], axis: int, tolerance: float) -> dict:
    name = AXES[axis]
    report = {"name": name, "display_unit": "mm" if axis == 2 else "deg",
              "tolerance_display": tolerance, "passed": False}
    if not math.isfinite(tolerance) or tolerance <= 0 or tolerance > 1e9:
        raise CalibrationError("each tolerance must be positive and finite")
    fit = [s for s in samples if s.group == "fit"]
    check = [s for s in samples if s.group == "check"]
    x = [s.raw[axis] for s in fit]
    y = [s.display[axis] for s in fit]
    cx = [s.raw[axis] for s in check]
    cy = [s.display[axis] for s in check]
    report.update(fit_count=len(fit), check_count=len(check))
    if (len(set(x)) < MIN_FIT or len(set(y)) < MIN_FIT or
            len(set(cx)) < MIN_CHECK or len(set(cy)) < MIN_CHECK):
        report["reason"] = "need >=3 distinct fit and >=2 distinct check positions per axis"
        return report
    if set(x) & set(cx) or set(y) & set(cy):
        report["reason"] = "check positions must be independent of fit positions"
        return report
    if min(cx) <= min(x) or max(cx) >= max(x) or min(cy) <= min(y) or max(cy) >= max(y):
        report["reason"] = "check positions must lie inside the observed fit range"
        return report
    # Reject data with too little excitation to distinguish a scale from noise.
    # This is an analysis heuristic, not a recommended robot travel distance.
    if max(y) - min(y) < 10 * tolerance:
        report["reason"] = "fit span is too small relative to selected tolerance"
        return report

    xmean = math.fsum(x) / len(x)
    ymean = math.fsum(y) / len(y)
    denom = math.fsum((v - xmean) ** 2 for v in x)
    slope = math.fsum((a - xmean) * (b - ymean) for a, b in zip(x, y)) / denom
    if not math.isfinite(slope) or slope == 0:
        report["reason"] = "no finite nonzero scale"
        return report
    zero = xmean - ymean / slope
    if not math.isfinite(zero) or not DINT_MIN <= zero <= DINT_MAX:
        report["reason"] = "estimated raw zero outside DINT"
        return report
    # Match the existing bridge contract: integer zero, not arbitrary intercept.
    raw_zero = round(zero)
    factor = 0.001 if axis == 2 else math.pi / 180
    scale_si = slope * factor
    fit_res = [((a - raw_zero) * slope - b) for a, b in zip(x, y)]
    check_res = [((a - raw_zero) * slope - b) for a, b in zip(cx, cy)]
    fit_max = max(map(abs, fit_res))
    check_max = max(map(abs, check_res))
    fit_rmse = math.sqrt(math.fsum(v * v for v in fit_res) / len(fit_res))
    check_rmse = math.sqrt(math.fsum(v * v for v in check_res) / len(check_res))
    if not all(math.isfinite(v) for v in
               (scale_si, fit_max, check_max, fit_rmse, check_rmse)):
        report["reason"] = "non-finite fit result"
        return report
    # Observed range only; no extrapolation, no mechanical or safety limits.
    # Include the observed TP5 and calculated endpoints to avoid rounding
    # excluding an observation used during fit. No extension beyond evidence.
    measured_si = [v * factor for v in y + cy]
    predicted_si = [(v - raw_zero) * scale_si for v in x + cx]
    lower, upper = min(measured_si + predicted_si), max(measured_si + predicted_si)
    if not all(map(math.isfinite, (lower, upper))) or scale_si == 0 or lower >= upper:
        report["reason"] = "invalid SI scale/range"
        return report
    report.update(
        passed=fit_max <= tolerance and check_max <= tolerance,
        raw_zero=raw_zero, display_units_per_count=slope,
        sign="+" if slope > 0 else "-",
        fit_rmse_display=fit_rmse, check_rmse_display=check_rmse,
        fit_max_error_display=fit_max, check_max_error_display=check_max,
        fit_residuals=[{"sample_id": s.sample_id, "error": v} for s, v in zip(fit, fit_res)],
        check_residuals=[{"sample_id": s.sample_id, "error": v} for s, v in zip(check, check_res)],
        candidate={"name": name, "unit": "m" if axis == 2 else "rad",
                   "raw_zero": raw_zero, "si_per_count": scale_si,
                   "minimum_si": lower, "maximum_si": upper},
    )
    report["reason"] = ("numeric fit passes; source and calibration still unverified"
                        if report["passed"] else "fit or independent check exceeds tolerance")
    return report


def assess(data: bytes, angular_tol: float, linear_tol: float) -> dict:
    if any(not math.isfinite(t) or t <= 0 or t > 1e9 for t in (angular_tol, linear_tol)):
        raise CalibrationError("tolerances must be finite and positive")
    samples = load_samples(data)
    axes = [fit_axis(samples, i, linear_tol if i == 2 else angular_tol) for i in range(4)]
    digest = hashlib.sha256(data).hexdigest()
    report = {
        "verified": False,
        "numeric_pass": all(a["passed"] for a in axes),
        "csv_sha256": digest,
        "sample_count": len(samples),
        "axes": axes,
        "warning": "Offline candidate only. No verification of producer, axis identity, "
                   "physical units, source freshness, timing or safety limits.",
    }
    if report["numeric_pass"]:
        report["candidate_calibration"] = {
            "verified": False,
            "evidence": f"UNVERIFIED offline fit, CSV SHA-256 {digest}; requires specialist review.",
            "axes": [a["candidate"] for a in axes],
        }
    return report


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path, help="filled CSV template, not synthetic data")
    p.add_argument("--angular-tol-deg", type=float, required=True,
                   help="reviewer's numeric fit tolerance for J1/J2/J4 in degrees")
    p.add_argument("--linear-tol-mm", type=float, required=True,
                   help="reviewer's numeric fit tolerance for J3 in mm")
    p.add_argument("--candidate", type=Path, help="new UNVERIFIED candidate JSON, only if fit passes")
    args = p.parse_args(argv)
    try:
        result = assess(args.csv.read_bytes(), args.angular_tol_deg, args.linear_tol_mm)
        print(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
        if not result["numeric_pass"]:
            print("Numeric checks failed. No candidate file written.", file=sys.stderr)
            return 1
        if args.candidate is not None:
            # Never overwrite an existing calibration file, even one marked verified.
            payload = json.dumps(result["candidate_calibration"], indent=2,
                                 allow_nan=False, ensure_ascii=False) + "\n"
            with args.candidate.open("x", encoding="utf-8") as f:
                f.write(payload)
            print("UNVERIFIED candidate saved. The real bridge will reject it.", file=sys.stderr)
    except (OSError, ValueError, csv.Error, OverflowError) as exc:
        print(f"Calibration assessment error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
