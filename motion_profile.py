"""Empirical, simulation-only joint-space motion baseline.

The J1 profile was identified from one local experiment. It is not a
controller rating or a safety limit. Other axes retain provisional speed caps.
"""
import math

PROFILE_ID = "comau_quintic_j1_v2"
J1_SPEED_DEG_S = 140.0  # nominal, before program/general overrides
J1_ACCEL_DEG_S2 = 200.0
J1_JERK_DEG_S3 = 1000.0
START_LAG_S = 0.10  # provisional dispatch latency, distinct from physical lag


def nominal_duration(origin, goal, speed_limits):
    if len(origin) != 4 or len(goal) != 4 or len(speed_limits) != 4:
        raise ValueError("four axes required")
    distances = tuple(abs(b-a) for a,b in zip(origin,goal))
    if any(not math.isfinite(x) for x in distances) or any(
            not math.isfinite(x) or x <= 0 for x in speed_limits):
        raise ValueError("invalid motion limits")
    caps = (min(speed_limits[0], J1_SPEED_DEG_S), *speed_limits[1:])
    # Quintic max velocity = 1.875 D/T; max acceleration = 10/sqrt(3) D/T²;
    # max jerk = 60 D/T³. J1 accel/jerk caps are provisional profile values.
    return max(.25, 1.875*max(d/v for d,v in zip(distances,caps)),
               math.sqrt((10/math.sqrt(3))*distances[0]/J1_ACCEL_DEG_S2),
               (60*distances[0]/J1_JERK_DEG_S3)**(1/3))


def blend_fraction(fraction):
    u = min(1.,max(0.,fraction))
    return u*u*u*(10.+u*(-15.+6.*u))


def profile_metadata():
    return {"id":PROFILE_ID, "scope":"local PDL simulation only",
            "j1_nominal_speed_deg_s":J1_SPEED_DEG_S,
            "j1_nominal_accel_deg_s2":J1_ACCEL_DEG_S2,
            "j1_nominal_jerk_deg_s3":J1_JERK_DEG_S3,
            "start_lag_s":START_LAG_S,
            "calibration":"provisional quintic motion fit; verify actual dynamics in MuJoCo"}
