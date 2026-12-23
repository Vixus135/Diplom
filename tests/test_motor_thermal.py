import ast
import copy
import math
from pathlib import Path
import unittest

from motor_thermal import (
    AMBIENT_C, COPPER_FACTOR, MOTORS_THERMAL, RATED_RISE_K,
    MotorThermalParameters, thermal_step, update_motor_temperatures,
)


class MotorThermalTest(unittest.TestCase):
    def test_acopos_parameters(self):
        self.assertEqual([p.thermal_tau_s for p in MOTORS_THERMAL], [600, 570, 900, 900])
        self.assertAlmostEqual(MOTORS_THERMAL[2].stator_resistance_ohm, 12.096670150757)
        for p in MOTORS_THERMAL:
            self.assertAlmostEqual(p.thermal_capacity_j_per_k * p.thermal_resistance_k_per_w,
                                   p.thermal_tau_s)

    def test_all_axes_warm_from_ambient_during_powered_motion(self):
        for p in MOTORS_THERMAL:
            t = AMBIENT_C
            for _ in range(3000):  # one simulated minute
                sample = thermal_step(p, t, p.rated_current_a * .45,
                                      p.axis_speed_nominal * .5, .02, powered=True)
                self.assertGreater(sample.temperature_c, t)
                t = sample.temperature_c
            self.assertGreater(t, AMBIENT_C)
            self.assertLess(t, sample.equilibrium_c)

    def test_rotation_heat_increases_with_actual_speed(self):
        for p in MOTORS_THERMAL:
            no_rotation = thermal_step(p, AMBIENT_C, .2, 0, 60, powered=True)
            rotation = thermal_step(p, AMBIENT_C, .2, p.axis_speed_nominal*.5, 60, powered=True)
            self.assertGreater(rotation.temperature_c, no_rotation.temperature_c)
            self.assertEqual(rotation.copper_w, no_rotation.copper_w)

    def test_current_squared_and_sign_independence(self):
        p = MOTORS_THERMAL[0]
        a = thermal_step(p, 40, 1, 200, .02, powered=True)
        b = thermal_step(p, 40, -2, -200, .02, powered=True)
        self.assertAlmostEqual(b.copper_w, 4*a.copper_w)
        self.assertAlmostEqual(a.speed_loss_w, b.speed_loss_w)
        self.assertAlmostEqual(a.copper_w, COPPER_FACTOR*p.stator_resistance_ohm)

    def test_hold_with_current_heats_without_motion(self):
        p = MOTORS_THERMAL[0]
        result = thermal_step(p, AMBIENT_C, p.rated_current_a, 0, 100, powered=True)
        self.assertGreater(result.temperature_c, AMBIENT_C)
        self.assertEqual(result.speed_loss_w, 0)

    def test_unpowered_cools_even_if_old_current_and_speed_nonzero(self):
        for p in MOTORS_THERMAL:
            result = thermal_step(p, 70, 5, 90, 60, powered=False)
            self.assertGreater(result.temperature_c, AMBIENT_C)
            self.assertLess(result.temperature_c, 70)
            self.assertEqual(result.heat_w, 0)
            self.assertEqual(result.equilibrium_c, AMBIENT_C)

    def test_warm_motor_may_cool_under_light_motion(self):
        p = MOTORS_THERMAL[0]
        result = thermal_step(p, 60, .2, 20, 1, powered=True)
        self.assertLess(result.temperature_c, 60)
        self.assertGreater(result.equilibrium_c, AMBIENT_C)

    def test_nominal_equilibrium_and_stable_large_step(self):
        for p in MOTORS_THERMAL:
            result = thermal_step(p, 25, p.rated_current_a, p.axis_speed_nominal,
                                  100*p.thermal_tau_s, powered=True)
            self.assertAlmostEqual(result.equilibrium_c, AMBIENT_C+RATED_RISE_K)
            self.assertAlmostEqual(result.temperature_c, result.equilibrium_c)

    def test_time_step_invariance(self):
        p = MOTORS_THERMAL[2]
        t = 25.0
        for _ in range(1000):
            t = thermal_step(p, t, 1, 900, .02, powered=True).temperature_c
        single = thermal_step(p, 25, 1, 900, 20, powered=True).temperature_c
        self.assertAlmostEqual(t, single, places=10)

    def test_zero_time_and_invalid_data(self):
        p = MOTORS_THERMAL[1]
        self.assertEqual(thermal_step(p, 37, 2, 300, 0, powered=True).temperature_c, 37)
        for current, speed, dt in ((float("nan"), 1, 1), (1, math.inf, 1), (1, 1, -.02)):
            with self.assertRaises(ValueError):
                thermal_step(p, 30, current, speed, dt, powered=True)
        with self.assertRaises(ValueError):
            MotorThermalParameters(0, 1, 1, 1)

    def test_shared_fields_updated_and_real_read_only_unchanged(self):
        joints = [{"temp": 25., "load": 12} for _ in range(4)]
        axes = [{"temp": 25., "curr": p.rated_current_a*.5, "speed": p.axis_speed_nominal*.5}
                for p in MOTORS_THERMAL]
        before = copy.deepcopy((joints, axes))
        update_motor_temperatures(joints, axes, simulation=False, powered=True, dt_s=60)
        self.assertEqual((joints, axes), before)
        update_motor_temperatures(joints, axes, simulation=True, powered=True, dt_s=60)
        for joint, axis in zip(joints, axes):
            self.assertGreater(joint["temp"], 25)
            self.assertEqual(joint["temp"], axis["temp"])
            self.assertTrue(axis["thermal_model_valid"])
            self.assertEqual(joint["load"], 12)

    def test_unknown_axis_and_invalid_sample(self):
        joints = [{"temp": 30} for _ in range(5)]
        axes = [{"temp": 30, "curr": .5, "speed": 3} for _ in range(5)]
        axes[0]["curr"] = float("nan")
        update_motor_temperatures(joints, axes, simulation=True, powered=True, dt_s=.02)
        self.assertFalse(axes[0]["thermal_model_valid"])
        self.assertEqual(joints[0]["temp"], 30)
        self.assertEqual(joints[4]["temp"], 30)
        self.assertNotIn("thermal_model_valid", axes[4])

    def test_app_calls_model_in_simulation_guard(self):
        source = (Path(__file__).resolve().parents[1] / "pril.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        sim_tick = next(node for node in ast.walk(tree)
                        if isinstance(node, ast.FunctionDef) and node.name == "sim_tick")
        simulation_blocks = [n for n in ast.walk(sim_tick)
                             if isinstance(n, ast.If) and isinstance(n.test, ast.Name)
                             and n.test.id == "simulation"]
        calls = [n for block in simulation_blocks for n in ast.walk(block)
                 if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                 and n.func.id == "update_motor_temperatures"]
        self.assertEqual(len(calls), 1)
        self.assertNotIn("target_temp=30+40", source)
        self.assertIn("dt_s=SIM_DT", source)


if __name__ == "__main__":
    unittest.main()
