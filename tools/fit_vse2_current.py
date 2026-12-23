"""Reproduce the local current-domain diagnostic fit on a supplied real log.

Run locally: python tools/fit_vse2_current.py PATH_TO_LOG
No logging, publishing, controller access or parameter writes. The printed
coefficients are suggestions, not automatically installed or physical ratings.
"""
import argparse
import csv
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter


def read_log(path):
    with open(path,encoding="utf-8-sig",newline="") as stream:
        r=csv.reader(stream)
        header=[v.strip() for v in next(r)]
        expected=["Cycle","Time_ms","Sample","J1_deg","Speed_d_per_ms",
                  "Accel_d_per_ms2","Curr1_A","Curr2_A","Curr3_A"]
        if header[:9]!=expected:
            raise ValueError("unexpected PDL log columns")
        data=np.asarray([[float(x) for x in row[:9]] for row in r if row],dtype=float)
    if not np.isfinite(data).all() or set(data[:,0])!=set(range(1,6)):
        raise ValueError("five complete cycles with finite values required")
    return data


def features(g):
    t,inv,n=np.unique(g[:,1]/1000,return_inverse=True,return_counts=True)
    q=np.bincount(inv,weights=g[:,3])/n
    if q[0]<85 or q[-1]>-85:
        raise ValueError("incomplete descending move")
    tk=np.arange(np.ceil(t.min()*1000),np.floor(t.max()*1000)+1)/1000
    qr=np.deg2rad(np.interp(tk,t,q))
    v=savgol_filter(qr,101,3,deriv=1,delta=.001)
    a=savgol_filter(qr,101,3,deriv=2,delta=.001)
    g=g[(g[:,3]<=85)&(g[:,3]>=-85)]
    v=np.interp(g[:,1]/1000,tk,v)
    a=np.interp(g[:,1]/1000,tk,a)
    return np.column_stack([v,a,np.tanh(v/.05),v*v]),g[:,6:9]


def fit(data):
    groups=[features(data[data[:,0]==i]) for i in range(1,6)]
    x=np.vstack([g[0] for g in groups[:3]])
    y=np.vstack([g[1] for g in groups[:3]])
    xt=np.vstack([g[0] for g in groups[3:]])
    yt=np.vstack([g[1] for g in groups[3:]])
    for i,cols,bounds,names in [
        (0,[1,0,2],(0,np.inf),["J1_ACCEL_A_PER_RAD_S2","J1_VISCOUS_A_PER_RAD_S","J1_COULOMB_A"]),
        (1,[1,3],(-np.inf,np.inf),["J2_ACCEL_COUPLING","J2_CENTRIPETAL_COUPLING"])]:
        result=least_squares(lambda p:x[:,cols]@p-y[:,i],[.1]*len(cols),
                             bounds=bounds,loss="soft_l1",f_scale=.1)
        for label,p in zip(names,result.x):
            print(f"{label} = {p:.6f}")
        print(f"J{i+1} held-out same-experiment current-domain RMSE: {np.sqrt(np.mean((xt[:,cols]@result.x-yt[:,i])**2)):.4f} A")
    # Derived conversion assumes the model's nominal moving masses, not real payload.
    print(f"J3 provisional hold A/N = {np.median(y[:,2])/(.6*9.81):.5f}")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log")
    args=parser.parse_args()
    fit(read_log(args.log))
