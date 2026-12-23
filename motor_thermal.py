"""Lumped motor-temperature model for the *simulation* of COMAU Rebel-S6.

Electrical data and thermal time constants come from the supplied ACOPOS
export. Heat-transfer coefficients and speed-related losses are estimates,
not a motor qualification or a real-controller temperature measurement.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

AMBIENT_C = 25.0
# Illustrative steady-state winding rise at the model's nominal current and
# speed. NOT a temperature limit or a manufacturer heat-transfer specification.
RATED_RISE_K = 65.0
# Provisional balanced-3-phase loss convention: assume reported stator
# resistance is line-to-line and current is line RMS. The export does not
# explicitly identify these conventions for this custom motor.
COPPER_FACTOR = 1.5
SPEED_LOSS_LINEAR = 0.15
SPEED_LOSS_QUADRATIC = 0.08


@dataclass(frozen=True)
class MotorThermalParameters:
    stator_resistance_ohm: float
    rated_current_a: float
    thermal_tau_s: float
    axis_speed_nominal: float  # deg/s for J1/J2/J4; mm/s for J3

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in (
            self.stator_resistance_ohm, self.rated_current_a,
            self.thermal_tau_s, self.axis_speed_nominal,
        )):
            raise ValueError("motor thermal parameters must be finite and positive")

    @property
    def rated_copper_w(self):
        return COPPER_FACTOR * self.stator_resistance_ohm * self.rated_current_a**2

    @property
    def thermal_resistance_k_per_w(self):
        # Derived from an explicit assumed rise; not available in ACOPOS export.
        return RATED_RISE_K / (self.rated_copper_w *
                               (1 + SPEED_LOSS_LINEAR + SPEED_LOSS_QUADRATIC))

    @property
    def thermal_capacity_j_per_k(self):
        return self.thermal_tau_s / self.thermal_resistance_k_per_w


# ACOPOS parameters 60, 57, 849 per axis from manuals/manual/info of motor for axes.txt.
# Nominal speeds are the existing axis limits in the application, not motor rpm.
MOTORS_THERMAL = (
    MotorThermalParameters(0.86033332347870, 5.703125, 600.0, 450.0),
    MotorThermalParameters(2.0976669788361, 3.09375, 570.0, 720.0),
    MotorThermalParameters(12.096670150757, 1.40625, 900.0, 1300.0),
    MotorThermalParameters(12.073329925537, 1.40625, 900.0, 2400.0),
)


@dataclass(frozen=True)
class ThermalSample:
    temperature_c: float
    equilibrium_c: float
    copper_w: float
    speed_loss_w: float

    @property
    def heat_w(self):
        return self.copper_w + self.speed_loss_w


def thermal_step(params: MotorThermalParameters, temperature_c: float,
                 current_a: float, speed_native: float, dt_s: float,
                 *, powered: bool, ambient_c: float = AMBIENT_C) -> ThermalSample:
    """Integrate heat balance for a constant input over one simulation step.

    Input current is an estimated RMS-equivalent value, not measured current.
    Speed is actual simulated joint speed, NOT target or override. Model of
    speed losses is normalized to the joint speed envelope due to unavailable
    transmission ratios. Cooling never depends on trajectory/GUI status.
    """
    if not all(math.isfinite(x) for x in (temperature_c, current_a, speed_native,
                                         dt_s, ambient_c)) or dt_s < 0:
        raise ValueError("nonfinite thermal input or negative timestep")
    if powered:
        copper = COPPER_FACTOR * params.stator_resistance_ohm * current_a**2
        speed_ratio = min(1.0, abs(speed_native) / params.axis_speed_nominal)
        speed_loss = params.rated_copper_w * (
            SPEED_LOSS_LINEAR * speed_ratio + SPEED_LOSS_QUADRATIC * speed_ratio**2
        )
    else:
        # Powered-off/braked simulation assumes no further motor heating.
        # It does not simulate passive back-driving or brake heating.
        copper = speed_loss = 0.0
    equilibrium = ambient_c + params.thermal_resistance_k_per_w * (copper + speed_loss)
    # Exact first-order solution: tau = Cth*Rth. expm1 avoids loss of precision
    # at dt=20ms; stable and monotonic towards equilibrium at constant input.
    fraction = -math.expm1(-dt_s / params.thermal_tau_s)
    temperature = temperature_c + (equilibrium - temperature_c) * fraction
    if not all(math.isfinite(x) for x in (copper, speed_loss, equilibrium, temperature)):
        raise ValueError("thermal calculation overflow")
    return ThermalSample(temperature, equilibrium, copper, speed_loss)


def update_motor_temperatures(joints, axes, *, simulation: bool,
                              powered: bool, dt_s: float) -> None:
    """Update the single shared simulation temperature for each COMAU axis.

    Intentionally no updates to real feedback mode or unknown extra axes.
    A bad numeric motor input freezes the old thermal estimate for that axis
    and explicitly marks it invalid; never substitutes a fake measurement.
    """
    if not simulation:
        return
    for j, axis, params in zip(joints, axes, MOTORS_THERMAL):
        try:
            sample = thermal_step(
                params, float(j["temp"]), float(axis["curr"]), float(axis["speed"]),
                dt_s, powered=powered,
            )
        except (KeyError, TypeError, ValueError, OverflowError):
            axis["thermal_model_valid"] = False
            axis["thermal_heat_w"] = None
            axis["thermal_equilibrium_c"] = None
            continue
        j["temp"] = sample.temperature_c
        axis.update(temp=sample.temperature_c,
                    thermal_model_valid=True, thermal_heat_w=sample.heat_w,
                    thermal_equilibrium_c=sample.equilibrium_c)
