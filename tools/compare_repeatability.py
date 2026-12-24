"""Compare logged positions without fitting to CSV rounding or a shifted center.

Standard library only. J1/J2/J4 in degrees; J3 in mm.
This operates on offline data and does not change robot parameters.
"""
import argparse
import csv
from decimal import Decimal
import json
from pathlib import Path
import re
from statistics import mean, stdev

APPROACHES = ("LOW_TO_CENTER", "HIGH_TO_CENTER")
POINTS = ("P1", "P2", "P3", "CENTER")


def unit(axis):
    return "mm" if axis == 3 else "deg"


def load_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return [{k.strip(): v.strip() for k, v in row.items()}
                for row in csv.DictReader(stream, skipinitialspace=True)]


def number(row, field):
    d = Decimal(row[field])
    if not d.is_finite():
        raise ValueError(f"{field}: non-finite value")
    return d


def fixed_decimal_step(values):
    """Report the CSV format's displayed increment, not encoder resolution."""
    matches = [re.fullmatch(r"[+-]?\d+\.(\d+)", value) for value in values]
    if not matches or any(m is None for m in matches):
        return None
    digits = {len(m.group(1)) for m in matches}
    return float(Decimal(1).scaleb(-digits.pop())) if len(digits) == 1 else None


def average(items):
    return float(mean(items))


def spread(items):
    return float(stdev(items)) if len(items) > 1 else None


def paired(rows, axis):
    """Return one metrics record per dataset, including reported-vs-recomputed errors."""
    key, target, err = f"J{axis}", f"Target_J{axis}", f"Error_J{axis}"
    by_cycle = {}
    for row in rows:
        k = (int(row["Cycle"]), row["Approach"])
        if k[1] not in APPROACHES or k in by_cycle:
            raise ValueError(f"duplicate/unknown approach: {k}")
        by_cycle[k] = row
    groups = sorted({k[0] for k in by_cycle})
    if not groups or len(by_cycle) != 2 * len(groups):
        raise ValueError(f"axis {axis}: incomplete approach pairs")
    low, high, bias, gaps, targets, discrepancy = [], [], [], [], [], []
    for c in groups:
        a, b = [by_cycle[(c, tag)] for tag in APPROACHES]
        t1, t2 = number(a, target), number(b, target)
        if t1 != t2:
            raise ValueError(f"axis {axis}, cycle {c}: different approach targets")
        targets.append(t1)
        x, y = number(a, key)-t1, number(b, key)-t2
        low.append(x)
        high.append(y)
        bias.append((x+y)/2)
        gaps.append(y-x)
        discrepancy.extend((abs(x-number(a, err)), abs(y-number(b, err))))
    return {"pairs": len(groups), "target_mean": average(targets),
            "target_span": float(max(targets)-min(targets)),
            "low_error": average(low), "high_error": average(high),
            "bias": average(bias), "signed_gap": average(gaps),
            "gap_abs_mean": average([abs(g) for g in gaps]),
            "gap_std": spread(gaps),
            "low_std": spread(low), "high_std": spread(high),
            "max_reported_error_discrepancy": float(max(discrepancy)),
            "display_step": fixed_decimal_step([r[key] for r in rows])}


def point_data(rows, axis):
    grouped = {p: [] for p in POINTS}
    seen = set()
    for row in rows:
        k = (int(row["Cycle"]), row["Point"])
        if k in seen or k[1] not in grouped:
            raise ValueError(f"duplicate/unknown point: {k}")
        seen.add(k)
        grouped[k[1]].append(number(row, f"J{axis}"))
    if not all(grouped.values()) or len(seen) != len({k[0] for k in seen})*len(POINTS):
        raise ValueError("incomplete point cycles")
    return grouped


def reference_pairs(rows, axis):
    """Adapt the fixed-reference PDL output to the legacy paired schema."""
    result = []
    for row in rows:
        if int(row["Axis"]) != axis:
            continue
        if row["Unit"] != unit(axis):
            raise ValueError(f"axis {axis}: inconsistent unit")
        for tag, actual, error in zip(APPROACHES, ("FromLow", "FromHigh"), ("ErrorLow", "ErrorHigh")):
            result.append({"Cycle": row["Cycle"], "Approach": tag,
                           f"J{axis}": row[actual], f"Target_J{axis}": row["Target"],
                           f"Error_J{axis}": row[error]})
    return result


def compare(sim_dir, real_dir, sim_suffix="", real_suffix="", sim_reference=None):
    axes, points = [], []
    srows = load_rows(sim_dir/f"all_axes_repeatability{sim_suffix}.csv")
    rrows = load_rows(real_dir/f"all_axes_repeatability{real_suffix}.csv")
    reference = load_rows(sim_reference) if sim_reference else None
    for axis in range(1, 5):
        sim_rows = (reference_pairs(reference, axis) if reference is not None else
                    load_rows(sim_dir/f"axis_j{axis}_test{sim_suffix}.csv"))
        sim = paired(sim_rows, axis)
        real = paired(load_rows(real_dir/f"axis_j{axis}_test{real_suffix}.csv"), axis)
        step = real["display_step"]
        # A conservative screen, not proof of backlash. Unknown rounding
        # (or truncation toward zero) can obscure up to two increments.
        resolved = (None if step is None else
                    max(sim["gap_abs_mean"], real["gap_abs_mean"]) >= 2*step)
        axes.append({"axis": axis, "unit": unit(axis), "sim": sim, "real": real,
                     "sim_minus_real_target": sim["target_mean"]-real["target_mean"],
                     "gap_resolved_at_csv_precision": resolved})
        sp, rp = point_data(srows, axis), point_data(rrows, axis)
        center_shift = mean(sp["CENTER"])-mean(rp["CENTER"])
        for p in POINTS:
            raw = mean(sp[p])-mean(rp[p])
            points.append({"axis": axis, "unit": unit(axis), "point": p,
                           "sim_mean": average(sp[p]), "real_mean": average(rp[p]),
                           "sim_std": spread(sp[p]), "real_std": spread(rp[p]),
                           "center_shift": float(center_shift), "raw_difference": float(raw),
                           "center_aligned_difference": float(raw-center_shift)})
    return {"axes": axes, "points": points,
            "note": "CSV display increment is not sensor accuracy. Center alignment is an analysis only; no coordinate shift is applied to the robot. Approach gap is not a direct mechanical backlash measurement."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim", required=True, type=Path)
    parser.add_argument("--real", required=True, type=Path)
    parser.add_argument("--sim-suffix", default="")
    parser.add_argument("--real-suffix", default="")
    parser.add_argument("--sim-reference", type=Path, help="axis_reference.csv from the fixed-reference test")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = json.dumps(compare(args.sim, args.real, args.sim_suffix, args.real_suffix, args.sim_reference),
                        ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(result+"\n", encoding="utf-8")
    else:
        print(result)


if __name__ == "__main__":
    main()
