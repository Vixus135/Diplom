"""Engineering power estimate for the COMAU Rebel S6 digital twin.

The model is deliberately explicit about what is estimated.  It does not turn
simulation values into measured controller telemetry.  Motor-side parameters
must be replaced by validated drive data before using the result for safety or
billing.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class AxisElectricalModel:
    kt_nm_per_a: float
    winding_resistance_ohm: float
    efficiency: float = 0.82
    is_prismatic: bool = False


@dataclass(frozen=True)
class PowerEstimate:
    axis_w: tuple[float, ...]
    mechanical_w: tuple[float, ...]
    copper_loss_w: tuple[float, ...]
    regenerative_w: float
    resistor_w: float
    auxiliary_w: float

    @property
    def consumed_w(self) -> float:
        return self.auxiliary_w + sum(self.axis_w)


# Explicit simulation baseline.  These are not a replacement for a motor YAML
# or measured DC-link data.  J3's torque-to-linear-force conversion is unknown,
# therefore its Kt is only a provisional force/current scale for the twin.
DEFAULT_AXIS_MODELS = (
    AxisElectricalModel(0.227295, 0.12),
    AxisElectricalModel(0.229980, 0.16),
    AxisElectricalModel(0.246826, 0.30, is_prismatic=True),
    AxisElectricalModel(0.247559, 0.30),
)


def estimate_power(
    currents_a: Iterable[float | None],
    velocities_native: Iterable[float | None],
    *,
    auxiliary_w: float = 36.0,
    models: tuple[AxisElectricalModel, ...] = DEFAULT_AXIS_MODELS,
    dc_bus_voltage: float = 48.0,
) -> PowerEstimate:
    """Estimate instantaneous electrical power.

    ``velocities_native`` are rad/s for revolute axes and m/s for J3.  Motor
    mechanical power is ``tau*qdot`` (or force*v for J3); copper losses are
    ``I²R``.  Negative mechanical power is separated into regeneration and a
    braking-resistor bucket instead of being counted as consumption.
    """
    axis = []
    mechanical = []
    copper = []
    regen = 0.0
    for index, (current, velocity) in enumerate(zip(currents_a, velocities_native)):
        if index >= len(models) or not isinstance(current, (int, float)) or not isinstance(velocity, (int, float)):
            axis.append(0.0)
            mechanical.append(0.0)
            copper.append(0.0)
            continue
        model = models[index]
        current = float(current)
        velocity = float(velocity)
        torque_or_force = model.kt_nm_per_a * current
        mech = torque_or_force * velocity
        copper_loss = current * current * model.winding_resistance_ohm
        mechanical.append(mech)
        copper.append(copper_loss)
        if mech < 0:
            regen += -mech
            axis.append(copper_loss)
        else:
            axis.append(mech / max(model.efficiency, 1e-6) + copper_loss)
    # Until a measured DC-link sink status is available, treat recovered
    # mechanical energy as dissipated by the braking resistor conservatively.
    resistor = regen
    return PowerEstimate(tuple(axis), tuple(mechanical), tuple(copper), regen, resistor, float(auxiliary_w))
