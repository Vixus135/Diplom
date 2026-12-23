import math
import importlib.util
import unittest

from motion_profile import nominal_duration, blend_fraction, START_LAG_S
from pdl_runtime import Motion
from pdl_scan import PdlScanClock
from motor_current import (FeedbackCurrentModel, estimate_j3_hold_current,
                           estimate_current, IDLE_A)


class CalibrationTests(unittest.TestCase):
    def test_smooth_trajectory_velocity_and_duration(self):
        motion=Motion((90.,-140.,0.,0.),(-90.,-140.,0.,0.),80.,False)
        actual=motion.origin
        values=[actual[0]]
        for _ in range(4000):
            q,done=motion.update(actual,.001,100.,(450.,720.,1300.,2400.),None,None)
            actual=q
            values.append(q[0])
            if done:
                break
        self.assertTrue(done)
        self.assertTrue(all(b<=a+1e-10 for a,b in zip(values,values[1:])))
        dt=.001
        vel=[(b-a)/dt for a,b in zip(values,values[1:])]
        acc=[(b-a)/dt for a,b in zip(vel,vel[1:])]
        self.assertLessEqual(max(abs(v) for v in vel),112.01)
        self.assertLess(max(abs(v) for v in acc),130.)
        self.assertAlmostEqual(len(vel)*dt,START_LAG_S+nominal_duration(motion.origin,motion.goal,(450,720,1300,2400))/.8,delta=.003)
        # Repeated target holds do not happen in the central moving region.
        self.assertTrue(all(abs(v)>1. for v in vel[650:2500]))
        self.assertAlmostEqual(values[-1],-90.)
        self.assertEqual(blend_fraction(0),0)
        self.assertEqual(blend_fraction(1),1)

    def test_scan_clock_separate_from_physics_and_pause(self):
        clock=PdlScanClock()
        scans=[]
        for i in range(1,21):
            elapsed=clock.consume(i*.001)
            if elapsed is not None:
                scans.append((i,elapsed))
        self.assertEqual([i for i,_ in scans],list(range(2,21,2)))
        self.assertTrue(all(abs(dt-.002)<1e-10 for _,dt in scans))
        self.assertIsNone(clock.consume(.020))
        self.assertIsNone(clock.consume(.021))
        self.assertAlmostEqual(clock.consume(.022),.002)
        with self.assertRaises(ValueError):
            clock.consume(.001)

    def feedback(self, *, pos=-140, v=-1.5, accel=-.5, powered=True):
        return FeedbackCurrentModel().update(
            position=(0.,math.radians(pos),0.,0.),
            velocity=(v,0.,0.,0.),acceleration=(accel,0.,0.,0.),
            efforts=(-4.,-2.,.6*9.81,0.),effort_limits=(120.,100.,250.,40.),
            rated_currents=(5.7,3.1,1.4,1.4),dt=.001,powered=powered)

    def test_current_model_measured_region_and_fallback(self):
        calibrated=self.feedback()
        self.assertLess(calibrated[0].signed_a,-1.)
        self.assertLess(calibrated[1].signed_a,-.1)
        self.assertAlmostEqual(calibrated[2].signed_a,-.157,delta=.001)
        self.assertGreater(calibrated[2].heating_a,abs(calibrated[2].signed_a))
        outside=self.feedback(pos=0)
        self.assertEqual(outside[0],estimate_current(0,-4.,120.,5.7))
        self.assertEqual(outside[1],estimate_current(1,-2.,100.,3.1))
        self.assertEqual(estimate_j3_hold_current(.6*9.81,250.,1.4),calibrated[2])
        self.assertTrue(all(c.heating_a==0 for c in self.feedback(powered=False)))

    def test_current_changes_with_actual_motion_not_program_time(self):
        neg=self.feedback(v=-1.5,accel=0)[0].signed_a
        pos=self.feedback(v=1.5,accel=0)[0].signed_a
        self.assertAlmostEqual(neg,-pos)
        self.assertAlmostEqual(self.feedback(v=0.,accel=0)[0].signed_a,0.)
        self.assertEqual(self.feedback(v=0.,accel=0)[0].heating_a,IDLE_A)


    @unittest.skipUnless(importlib.util.find_spec("mujoco"),"optional actual MuJoCo runtime")
    def test_actual_mujoco_gravity_compensation_is_actuator_effort(self):
        import mujoco
        model=mujoco.MjModel.from_xml_string("""
        <mujoco>
          <option timestep="0.001" gravity="0 0 -9.81"/>
          <worldbody>
            <body gravcomp="1">
              <joint name="J3" type="slide" axis="0 0 1"
                     actuatorgravcomp="true" actuatorfrcrange="-250 250"/>
              <geom type="sphere" size=".05" mass=".6"/>
            </body>
          </worldbody>
          <actuator><position joint="J3" kp="4200" forcerange="-250 250"/></actuator>
        </mujoco>
        """)
        data=mujoco.MjData(model)
        mujoco.mj_forward(model,data)
        for _ in range(100):
            mujoco.mj_step(model,data)
        self.assertAlmostEqual(float(data.qfrc_actuator[0]),.6*9.81,places=5)
        self.assertAlmostEqual(float(data.actuator_force[0]),0.,places=5)
        self.assertAlmostEqual(float(data.qpos[0]),0.,places=6)
        self.assertAlmostEqual(estimate_j3_hold_current(float(data.qfrc_actuator[0]),250.,1.4).signed_a,-.157,delta=.001)


if __name__ == "__main__":
    unittest.main()
