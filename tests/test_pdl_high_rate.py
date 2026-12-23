"""One-millisecond actual-frame scheduling and signed-current regression."""
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

from motor_current import AXIS_GAINS, IDLE_A, estimate_current
from pdl_scan import run_pdl_batch, PdlScanClock
from pdl_runtime import Machine, Motion, RunLogs, Snapshot, parse_program
from pdl_telemetry import RunTelemetry

ROOT = Path(__file__).resolve().parents[1]


class CurrentTests(unittest.TestCase):
    def test_signed_current_changes_sign_and_heat_is_positive(self):
        positive = estimate_current(0,40.,120.,5.7)
        negative = estimate_current(0,-40.,120.,5.7)
        self.assertAlmostEqual(positive.signed_a,AXIS_GAINS[0]*5.7/3)
        self.assertEqual(negative.signed_a,-positive.signed_a)
        self.assertEqual(positive.heating_a,negative.heating_a)
        self.assertGreater(negative.heating_a,abs(negative.signed_a))
        idle=estimate_current(0,0.,120.,5.7)
        self.assertEqual(idle.signed_a,0.)
        self.assertEqual(idle.heating_a,IDLE_A)

    def test_saturation_and_other_axes_uncalibrated(self):
        self.assertEqual(estimate_current(1,-1000.,100.,3.).signed_a,-3.)
        self.assertEqual(estimate_current(2,100.,100.,2.).signed_a,2.)
        self.assertEqual(estimate_current(0,100.,120.,5.,powered=False).heating_a,0.)
        with self.assertRaises(ValueError):
            estimate_current(0,math.nan,120.,5.)

    def test_pdl_stops_without_an_extra_physics_frame(self):
        calls=[]
        result=run_pdl_batch(20,.001,
            lambda dt,first: len(calls)<3,
            lambda: calls.append("step") or 42,
            lambda f: f==42)
        self.assertEqual(result,3)
        self.assertEqual(calls,["step"]*3)

    def test_speed2_high_rate_uses_actual_frames_and_keeps_five_cycles(self):
        source=(ROOT/'for progs'/'speed2.pdl').read_text(encoding="utf-8-sig")
        with tempfile.TemporaryDirectory() as root:
            logs=RunLogs(root,lambda _:None)
            vm=Machine(parse_program(source),logs)
            trace=RunTelemetry(logs.directory,vm.program.name,source,.001)
            logs.write_observer=trace.record_write
            actual,target=(0.,)*4,(0.,)*4
            signed=(0.,)*4
            heat=(IDLE_A,)*4
            motion=None
            moves=[]
            frame_ready=False
            clock=PdlScanClock()
            def submit(move):
                nonlocal motion
                moves.append(move)
                motion=Motion(actual,move.goal,move.speed,move.linear)
            def advance(dt,first):
                nonlocal target,motion
                if not frame_ready:
                    return True
                if motion is not None:
                    target,done=motion.update(actual,dt,100,(450,720,1300,2400),None,None)
                    if done: motion=None
                elapsed=clock.consume(trace.time_s)
                if elapsed is not None:
                    vm.tick(elapsed,Snapshot(actual,signed,trace.time_s),motion is not None,submit)
                return not vm.finished
            def step():
                # Deterministic fake lagging plant, not actual MuJoCo.
                nonlocal actual,signed,heat
                prev=actual
                effort=tuple(limit*max(-1.,min(1.,(t-a)*.06)) for t,a,limit in zip(target,actual,(120.,100.,250.,40.)))
                actual=tuple(a+.03*(t-a) for a,t in zip(actual,target))
                v=tuple((a-b)/.001 for a,b in zip(actual,prev))
                currents=tuple(estimate_current(i,e,lim,nom) for i,(e,lim,nom) in enumerate(zip(effort,(120.,100.,250.,40.),(5.7,3.1,1.4,1.4))))
                signed=tuple(c.signed_a for c in currents)
                heat=tuple(c.heating_a for c in currents)
                return .001, v, effort
            def record(frame):
                nonlocal frame_ready
                dt,v,effort=frame
                trace.record_step(dt=dt,actual=actual,target=target,velocity=v,current=heat,
                    signed_current=signed,effort=effort,temperature=(25.,)*4,
                    cycle=vm.values.get("CYCLE_COUNT"),pdl_sample=vm.values.get("SAMPLE_COUNT"),
                    line=vm.line,phase="test",gen_override=100,program_override=80)
                frame_ready=True
                return True
            for _ in range(5000):
                run_pdl_batch(20,.001,advance,step,record)
                if vm.finished: break
            self.assertTrue(vm.finished)
            self.assertEqual(len(moves),15)
            trace.finish(completed=True,reason="complete",pdl_files=logs.file_stats)
            with (logs.directory/"ax_log_joints.txt").open() as f:
                rows=list(csv.DictReader(f,skipinitialspace=True))
            self.assertEqual({int(row["Cycle"]) for row in rows},set(range(1,6)))
            counts=[sum(int(r["Cycle"])==i for r in rows) for i in range(1,6)]
            self.assertTrue(all(1200<n<1800 for n in counts),counts)
            for i in range(1,6):
                group=[r for r in rows if int(r["Cycle"])==i]
                self.assertLessEqual(float(group[-1]["J1"]),-89.9)
            self.assertTrue(any(float(r["Curr"])<0 for r in rows))
            with (trace.directory/"simulation_telemetry.csv").open() as f:
                feedback={r["sample_id"]:r for r in csv.DictReader(f)}
            with (trace.directory/"pdl_writes.csv").open() as f:
                writes=list(csv.DictReader(f))
            for row,write in zip(rows,writes[1:]):
                frame=feedback[write["physics_sample_id"]]
                self.assertAlmostEqual(float(row["Curr"]),float(frame["J1_current_signed_est_A"]),places=8)
                self.assertGreaterEqual(float(frame["J1_current_est_A"]),abs(float(row["Curr"]))-1e-10)
            status=json.loads((trace.directory/"run.json").read_text())
            self.assertEqual(status["nominal_step_s"],.001)
            self.assertEqual(status["schema_version"],2)
            self.assertAlmostEqual(status["simulation_time_s"],status["physics_samples"]*.001,places=7)
            print("speed2 high-rate counts (fake plant):",counts)


if __name__ == "__main__":
    unittest.main()
