"""Simulation-only motor current estimates; never used to command real drives.

The original effort gain remains a fallback. The new current-domain model
uses actual kinematics in a limited experimental region and gravity support
for J3. None of its constants are measured motor/gearbox ratings.
"""
from dataclasses import dataclass
import math

# Fit of |I_real| = gain * (I_old - 0.2 A) on 35 angle points,
# cycles 1–3. Cycles 4–5 of the same experiment held out.
J1_GAIN = 0.597375
AXIS_GAINS = (J1_GAIN, 1.0, 1.0, 1.0)
CURRENT_MODEL_ID = "kinematic_effort_hybrid_v2"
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
        "signed_current": "hybrid actual-kinematics/effort estimate; not measured drive current",
        "heating_current": "hypot(signed current proxy, 0.2 A idle magnitude), not measured RMS",
        "fallback_axis_gains": dict(zip(("J1","J2","J3","J4"),AXIS_GAINS)),
        "j1_coefficients_A": {"acceleration":J1_ACCEL_A_PER_RAD_S2,
                             "viscous":J1_VISCOUS_A_PER_RAD_S,"coulomb":J1_COULOMB_A},
        "j2_coefficients_A":{"acceleration_coupling":J2_ACCEL_COUPLING,
                             "centripetal_coupling":J2_CENTRIPETAL_COUPLING},
        "j3_A_per_N":J3_A_PER_NEWTON,
        "feedback_filter_s":FEEDBACK_FILTER_S,
        "calibration":"effective current-domain parameters from one experiment, not identified mechanical constants",
        "validity":"J1/J2 near folded stationary J2; fallback elsewhere; J3 provisional hold scaling",
        "sign_convention":"J1/J2 fit in measured direction, J3 observed holding polarity; verify opposite direction",
    }


# Current-domain fit (rad, s, A), not identified motor-side inertia in kg*m².
# Calibrated only near the stationary, folded J2 experimental configuration.
J1_ACCEL_A_PER_RAD_S2 = .183972
J1_VISCOUS_A_PER_RAD_S = .326202
J1_COULOMB_A = .618668
J2_ACCEL_COUPLING = .021129
J2_CENTRIPETAL_COUPLING = -.074446
J3_A_PER_NEWTON = -.02667  # observed holding polarity and nominal modeled mass
FEEDBACK_FILTER_S = .02


class FeedbackCurrentModel:
    """Empirical current predictors on actual physics kinematics.

    Priority: preserve total joint actuator force for diagnostics/loads.
    Use calibrated effective inertia/friction/coupling in the measured region;
    smoothly return to the original effort model away from that configuration.
    J3 includes gravity-feedforward effort routed through qfrc_actuator.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.velocity = self.acceleration = None

    def update(self, *, position, velocity, acceleration, efforts, effort_limits,
               rated_currents, dt, powered=True):
        groups=(position,velocity,acceleration,efforts,effort_limits,rated_currents)
        if any(len(g)!=4 or not all(math.isfinite(x) for x in g) for g in groups):
            raise ValueError("invalid full physics frame")
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("invalid physics frame time")
        if not powered:
            self.reset()
            return tuple(estimate_current(i,e,l,r,powered=False)
                         for i,(e,l,r) in enumerate(zip(efforts,effort_limits,rated_currents)))
        alpha = -math.expm1(-dt/FEEDBACK_FILTER_S)
        if self.velocity is None:
            self.velocity, self.acceleration = tuple(velocity),tuple(acceleration)
        else:
            self.velocity = tuple(a+alpha*(b-a) for a,b in zip(self.velocity,velocity))
            self.acceleration = tuple(a+alpha*(b-a) for a,b in zip(self.acceleration,acceleration))
        v,a=self.velocity,self.acceleration
        # position[1] in radians; J3 velocity in m/s.
        def fade(value,inner,outer):
            u=max(0.,min(1.,(abs(value)-inner)/(outer-inner)))
            return 1.-u*u*(3.-2.*u)
        weight = (fade(math.degrees(position[1])+140.,2.,8.)
                  *fade(v[1],.015,.10)*fade(v[2],.001,.01)*fade(v[3],.015,.10))
        fitted = (
            J1_ACCEL_A_PER_RAD_S2*a[0]+J1_VISCOUS_A_PER_RAD_S*v[0]
            +J1_COULOMB_A*math.tanh(v[0]/.05),
            J2_ACCEL_COUPLING*a[0]+J2_CENTRIPETAL_COUPLING*v[0]**2,
            J3_A_PER_NEWTON*efforts[2],
        )
        result=[]
        for i,(effort,limit,rated) in enumerate(zip(efforts,effort_limits,rated_currents)):
            baseline=estimate_current(i,effort,limit,rated)
            if i<2:
                signed=baseline.signed_a+weight*(fitted[i]-baseline.signed_a)
            elif i==2:
                signed=fitted[i]
            else:
                signed=baseline.signed_a
            signed=max(-rated,min(rated,signed))
            result.append(MotorCurrent(signed, math.hypot(signed,IDLE_A),baseline.effort_ratio))
        return tuple(result)


def estimate_j3_hold_current(gravity_effort, effort_limit, rated_current):
    """Gravity compensation at the present modeled pose, only while energized."""
    base=estimate_current(2,gravity_effort,effort_limit,rated_current)
    signed=max(-rated_current,min(rated_current,J3_A_PER_NEWTON*gravity_effort))
    return MotorCurrent(signed,math.hypot(signed,IDLE_A),base.effort_ratio)
