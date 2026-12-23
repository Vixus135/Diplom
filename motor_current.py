"""Simulation-only motor current estimates; never used to command real drives.

J1's effective torque→current gain is a preliminary fit to one speed2
experiment, not a measured motor/gearbox constant. Other axes remain uncalibrated.
"""
from dataclasses import dataclass
import math

# Fit of |I_real| = gain * (I_old - 0.2 A) on 35 angle points,
# cycles 1–3. Cycles 4–5 of the same experiment held out.
J1_GAIN = 0.597375
AXIS_GAINS = (J1_GAIN, 1.0, 1.0, 1.0)
CURRENT_MODEL_ID = "signed_effort_gain_v1"
IDLE_A = 0.2  # existing provisional unloaded energized current magnitude


@dataclass(frozen=True)
class MotorCurrent:
    signed_a: float
    heating_a: float
    effort_ratio: float


def estimate_current(axis, effort, effort_limit, rated_current, *, powered=True):
    """Signed torque-related proxy and nonnegative RMS-equivalent heat proxy.

    effort is the *signed* local joint actuator effort (Nm or N for J3).
    The 0.2 A unloaded component is kept separately in quadrature; it cannot
    be given an arbitrary sign as if it were the torque-producing current.
    """
    if not 0 <= axis < len(AXIS_GAINS):
        raise ValueError("invalid motor axis")
    if not all(math.isfinite(x) for x in (effort, effort_limit, rated_current)):
        raise ValueError("nonfinite motor current input")
    if effort_limit <= 0 or rated_current <= 0:
        raise ValueError("invalid actuator envelope or rated current")
    ratio = max(-1., min(1., effort/effort_limit))
    if not powered:
        return MotorCurrent(0., 0., 0.)
    signed = AXIS_GAINS[axis] * rated_current * ratio
    return MotorCurrent(signed, math.hypot(signed, IDLE_A), abs(ratio))


def model_metadata():
    return {
        "id": CURRENT_MODEL_ID,
        "signed_current": "signed joint actuator effort × preliminary gain; not measured drive current",
        "heating_current": "hypot(signed torque-current proxy, 0.2 A idle magnitude), not measured RMS",
        "axis_gains": dict(zip(("J1","J2","J3","J4"), AXIS_GAINS)),
        "calibration": "J1 only, speed2 one experiment, cycles 1–3, angles +85..-85 deg, 5 deg grid",
        "other_axes": "uncalibrated",
        "sign_convention": "same orientation as modeled joint actuator effort; compare bidirectional real logs to verify",
    }
