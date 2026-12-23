"""Regression: correlate actual feedback with original speed2 WRITE records."""
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

from pdl_runtime import Machine, Motion, RunLogs, Snapshot, parse_program
from pdl_telemetry import RunTelemetry

ROOT = Path(__file__).resolve().parents[1]


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


class PdlTelemetryTests(unittest.TestCase):
    def test_exact_speed2_original_and_timestamped_feedback(self):
        source = (ROOT / "for progs" / "speed2.pdl").read_text(encoding="utf-8-sig")
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root, lambda _: None)
            vm = Machine(parse_program(source), logs)
            trace = RunTelemetry(logs.directory, vm.program.name, source, .02)
            logs.write_observer = trace.record_write
            actual, target, current = (0.,)*4, (0.,)*4, (.2,)*4
            motion = None

            def submit(move):
                nonlocal motion
                motion = Motion(actual, move.goal, move.speed, move.linear)

            # Same ordering as GUI: advance target, execute PDL reading previous
            # feedback, step model, record resulting feedback. This fake plant
            # is intentionally not claimed to be MuJoCo.
            for _ in range(10000):
                if motion is not None:
                    target, done = motion.update(actual,.02,100,(450,720,1300,2400),None,None)
                    if done:
                        motion = None
                vm.tick(.02, Snapshot(actual,current), motion is not None, submit)
                if vm.finished:
                    break
                previous = actual
                actual = tuple(a+.5*(b-a) for a,b in zip(actual,target))
                v = tuple((a-b)/.02 for a,b in zip(actual,previous))
                current = tuple(.2+abs(x)*.002 for x in v)
                trace.record_step(dt=.02, actual=actual, target=target,velocity=v,
                    current=tuple(abs(x) for x in current),signed_current=current,effort=(0.,)*4,temperature=(25.,)*4,
                    cycle=vm.values.get("CYCLE_COUNT"),pdl_sample=vm.values.get("SAMPLE_COUNT"),
                    line=vm.line,phase="test",gen_override=100,program_override=80)
            self.assertTrue(vm.finished)
            trace.finish(completed=True,reason="complete",pdl_files=logs.file_stats)
            write_rows = read_csv(trace.directory / "pdl_writes.csv")
            samples = read_csv(trace.directory / "simulation_telemetry.csv")
            sample_lookup = {r["sample_id"]:r for r in samples}
            self.assertGreater(len(samples),100)
            self.assertEqual(len(samples),trace.samples)
            original = (logs.directory/"ax_log_joints.txt").read_text().splitlines()
            self.assertEqual(original[0],"Cycle, Time, J1, Curr")
            self.assertEqual({line.split(",")[0] for line in original[1:]},{"1","2","3","4","5"})
            self.assertEqual(len(write_rows),len(original))
            self.assertEqual(write_rows[0]["physics_sample_id"],"")
            for write in write_rows[1:]:
                physics = sample_lookup[write["physics_sample_id"]]
                cycle,count,j1,curr = write["text"].strip().split(", ")
                self.assertEqual(write["pdl_cycle"],cycle)
                self.assertEqual(write["pdl_sample_count"],count)
                self.assertEqual(write["simulation_time_s"],physics["simulation_time_s"])
                self.assertAlmostEqual(float(j1),float(physics["J1_actual_deg"]),places=8)
                self.assertAlmostEqual(float(curr),float(physics["J1_current_signed_est_A"]),places=8)
            self.assertTrue(any(float(r["J1_actual_deg"]) != float(r["J1_target_deg"]) for r in samples))
            self.assertTrue(any(float(r["J1_velocity_deg_s"]) < 0 for r in samples))
            status = json.loads((trace.directory/"run.json").read_text())
            self.assertEqual(status["status"],"COMPLETED")
            self.assertEqual(status["pdl_files"]["ax_log_joints.txt"]["writes"],len(original))
            self.assertEqual(status["physics_samples"],len(samples))

    def test_early_stop_keeps_partial_data_and_reports_reason(self):
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root,lambda _:None)
            trace = RunTelemetry(logs.directory,"P","PROGRAM P",.02)
            logs.write_observer = trace.record_write
            logs.open("H",r"C:\\elsewhere\\data.txt","W")
            logs.write("H","Cycle, Time, J1, Curr\n",{"line":6})
            logs.close_all()
            trace.finish(completed=False,reason="move rejected",pdl_files=logs.file_stats)
            self.assertEqual(read_csv(trace.directory/"simulation_telemetry.csv"),[])
            status=json.loads((trace.directory/"run.json").read_text())
            self.assertEqual(status["physics_samples"],0)
            self.assertEqual(status["status"],"STOPPED_OR_ERROR")
            self.assertEqual(status["reason"],"move rejected")
            self.assertEqual(status["pdl_files"]["data.txt"]["writes"],1)
            self.assertEqual(read_csv(trace.directory/"pdl_writes.csv")[0]["physics_sample_id"],"")

    def test_constant_cannot_read_invented_initial_feedback(self):
        source = "PROGRAM P\nCONST\n  c = $CRNT_DATA[1].MTR_CURR[1]\nBEGIN\nEND P"
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaisesRegex(ValueError,"нет кадра"):
                Machine(parse_program(source),RunLogs(root,lambda _:None))

    def test_invalid_frame_is_not_logged_and_pause_time_not_fabricated(self):
        with tempfile.TemporaryDirectory() as root:
            trace = RunTelemetry(root,"P","source",.02)
            args=dict(dt=.02,actual=(1.,2.,3.,4.),target=(0.,)*4,velocity=(0.,)*4,
                      current=(.2,)*4,signed_current=(0.,)*4,effort=(0.,)*4,temperature=(25.,)*4,cycle=None,
                      pdl_sample=None,line=1,phase="run",gen_override=50,program_override=80)
            trace.record_step(**args)
            with self.assertRaises(ValueError):
                trace.record_step(**{**args,"actual":(math.nan,0,0,0)})
            trace.record_step(**args)
            trace.finish(completed=False,reason="STOP",pdl_files={})
            rows=read_csv(trace.directory/"simulation_telemetry.csv")
            self.assertEqual([r["simulation_time_s"] for r in rows],["0.020000000","0.040000000"])
            self.assertEqual([r["sample_id"] for r in rows],["1","2"])
            self.assertEqual(rows[1]["pdl_cycle"],"")


if __name__ == "__main__":
    unittest.main()
