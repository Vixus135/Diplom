"""Reproduce the *legacy* current-gain estimate from two speed2 logs.
Usage: python tools/fit_j1_current_gain.py OLD_SIM_LOG REAL_LOG

Only valid for the prior simulator mapping I_old = 0.2 + rated * abs(effort)/limit.
Not an identifier for the reducer or physical motor torque constant.
"""
import argparse
import csv
import json
import math
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path
from statistics import mean

GRID = tuple(range(-85, 86, 5))
TRAIN = (1, 2, 3)
HOLDOUT = (4, 5)


def read_log(path):
    cycles = defaultdict(list)
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        r = csv.reader(stream)
        if [x.strip() for x in next(r)] != ["Cycle","Time","J1","Curr"]:
            raise ValueError(f"{path}: expected Cycle, Time, J1, Curr")
        for row in r:
            if not row:
                continue
            c,t,x,y = map(float,row)
            if int(c) != c or not all(math.isfinite(z) for z in (c,t,x,y)):
                raise ValueError("invalid log row")
            cycles[int(c)].append((x,y))
    if set(cycles) != set(TRAIN+HOLDOUT):
        raise ValueError("expected exactly 5 cycles")
    return cycles


def aligned_cycle(rows, transform):
    bins = defaultdict(list)
    for x,y in rows:
        bins[x].append(transform(y))
    xs=sorted(bins)
    ys=[mean(bins[x]) for x in xs]
    if not xs or xs[0] > GRID[0] or xs[-1] < GRID[-1]:
        raise ValueError("not enough common angle coverage")
    result=[]
    for x in GRID:
        i=bisect_left(xs,x)
        if xs[i] == x:
            result.append(ys[i])
        else:
            t=(x-xs[i-1])/(xs[i]-xs[i-1])
            result.append(ys[i-1]+t*(ys[i]-ys[i-1]))
    return result


def estimate_gain(old, real):
    a={c:aligned_cycle(old[c],lambda v:max(0.,v-.2)) for c in TRAIN+HOLDOUT}
    b={c:aligned_cycle(real[c],abs) for c in TRAIN+HOLDOUT}
    numerator=sum(x*y for c in TRAIN for x,y in zip(a[c],b[c]))
    denom=sum(x*x for c in TRAIN for x in a[c])
    if denom <= 0:
        raise ValueError("no effort variation")
    gain=numerator/denom
    def metrics(subset):
        old_error=[x+.2-y for c in subset for x,y in zip(a[c],b[c])]
        new_error=[gain*x-y for c in subset for x,y in zip(a[c],b[c])]
        def stats(err):
            return {"mae_A":mean(map(abs,err)),"rmse_A":math.sqrt(mean(e*e for e in err)),"bias_A":mean(err)}
        return {"old":stats(old_error),"fit":stats(new_error)}
    return {"gain":gain,"fit_cycles":TRAIN,"holdout_cycles":HOLDOUT,
            "grid_deg":list(GRID),"train":metrics(TRAIN),"holdout":metrics(HOLDOUT),
            "note":"offline rescaling of old simulation data; not a new physics run; same experiment holdout"}


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("old_sim_log")
    p.add_argument("real_log")
    args=p.parse_args()
    print(json.dumps(estimate_gain(read_log(args.old_sim_log), read_log(args.real_log)),indent=2))
