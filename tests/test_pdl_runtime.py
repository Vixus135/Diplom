"""Regression with the repository's unchanged real-robot PDL source.
The test plant is intentionally deterministic; no GUI, MuJoCo or real hardware.
"""
import csv
import math
from pathlib import Path
import tempfile
import unittest

from pdl_runtime import Machine, Motion, PdlError, RunLogs, Snapshot, parse_program
from trajectory_rules import DEFAULT_POLYGON, parse_rules, check_segment

ROOT = Path(__file__).resolve().parents[1]
RULES = parse_rules([
    {'enabled': True, 'type': 'max_speed', 'value': '80'},
    {'enabled': True, 'type': 'safe_zone_poly', 'value': DEFAULT_POLYGON},
])


def xyz(q):
    a,b = map(math.radians,q[:2])
    return (428*math.cos(a)+321*math.cos(a+b), 428*math.sin(a)+321*math.sin(a+b),q[2])


class Plant:
    def __init__(self, source, root):
        self.actual = (0.,0.,0.,0.)
        self.currents = (.2,)*4
        self.motion = None
        self.console = []
        self.moves = []
        self.logs = RunLogs(root,self.console.append)
        self.vm = Machine(parse_program(source),self.logs)

    def submit(self, m):
        self.assert_goal(m.goal)
        previous = xyz(self.actual)[:2]
        for k in range(1,1001):
            q = tuple(a+(b-a)*k/1000 for a,b in zip(self.actual,m.goal))
            xy = xyz(q)[:2]
            check_segment(RULES,previous,xy,q[1],m.speed,0,'test')
            previous = xy
        self.moves.append(m)
        self.motion = Motion(self.actual,m.goal,m.speed,m.linear)

    @staticmethod
    def assert_goal(goal):
        for value,(lo,hi) in zip(goal,[(-132,132),(-150,150),(-50,150),(-2700,2700)]):
            if not lo <= value <= hi:
                raise ValueError('axis limit')

    def step(self):
        if self.motion:
            target, done = self.motion.update(self.actual,.02,100,(450,720,1300,2400),xyz,None)
            # Fake plant: small lag, current varies with actual joint motion.
            previous = self.actual
            self.actual = tuple(a+.5*(b-a) for a,b in zip(self.actual,target))
            self.currents = tuple(.2+abs(a-b)*.12 for a,b in zip(self.actual,previous))
            if done:
                self.motion = None
        self.vm.tick(.02,Snapshot(self.actual,self.currents),self.motion is not None,self.submit)

    def finish(self):
        for _ in range(10000):
            self.step()
            if self.vm.finished:
                return
        raise AssertionError('program did not terminate')


class PdlTests(unittest.TestCase):
    def test_exact_speed2(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant((ROOT/'for progs'/'speed2.pdl').read_text(encoding='utf-8-sig'),root)
            p.finish()
            self.assertEqual(len(p.moves),15)
            self.assertEqual(sum(m.advance for m in p.moves),5)
            log = p.logs.directory/'ax_log_joints.txt'
            with log.open(encoding='utf-8') as f:
                rows = list(csv.reader(f,skipinitialspace=True))
            self.assertEqual(rows[0],['Cycle','Time','J1','Curr'])
            self.assertEqual({int(r[0]) for r in rows[1:]},set(range(1,6)))
            self.assertGreater(len(rows),100)
            for cycle in range(1,6):
                samples = [r for r in rows[1:] if int(r[0]) == cycle]
                self.assertEqual([int(r[1]) for r in samples], list(range(1,len(samples)+1)))
                self.assertGreater(float(samples[0][2]),80)
                self.assertLessEqual(float(samples[-1][2]),-89.9)
                self.assertGreater(len({float(r[3]) for r in samples}),1)
            self.assertFalse(p.logs.handles)
            self.assertEqual(list(Path(root).iterdir()),[p.logs.directory])

    def test_previous_demo(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant((ROOT/'Demo.pdl').read_text(encoding='utf-8-sig'),root)
            p.finish()
            self.assertEqual([m.speed for m in p.moves],[50]*3)
            self.assertEqual(p.moves[-1].goal,(0,0,0,0))

    def test_console_case_and_comment(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM Log\nBEGIN\nWRITE ('Hello -- World', NL) -- comment\nEND Log",root)
            p.finish()
            self.assertEqual(p.console,['Hello -- World\n'])

    def test_hold_resume_preserves_vm(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM P\nBEGIN\nMOVE TO {45, -50, 0, 0}\nWRITE ('done', NL)\nEND P",root)
            p.step()
            for _ in range(10): p.step()
            pc, before = p.vm.pc,p.actual
            p.motion.resume(before)
            self.assertEqual(p.vm.pc,pc)
            self.assertEqual(p.motion.origin,before)
            p.finish()
            self.assertEqual(p.console,['done\n'])

    def test_rules_still_apply(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM P\nBEGIN\n$CNFG_CARE := FALSE\nMOVE TO {180, 0,0,0}\nEND P",root)
            with self.assertRaises(PdlError):
                p.finish()
            self.assertFalse(p.moves)

    def test_file_path_contained_and_append(self):
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root,lambda x:None)
            logs.open('H','../../Outside.txt','w')
            logs.write('H','one\n')
            logs.close('H')
            logs.open('H','C:\\Users\\Test\\Outside.txt','WA')
            logs.write('H','two\n')
            logs.close_all()
            self.assertEqual((logs.directory/'Outside.txt').read_text(),'one\ntwo\n')
            self.assertEqual(list(Path(root).iterdir()),[logs.directory])
            with self.assertRaises(PdlError):
                logs.open('H','NUL','W')

    def test_invalid_syntax_and_goto(self):
        for code in ('PROGRAM P\nBEGIN\nIF TRUE THEN\nEND P',
                     'PROGRAM P\nBEGIN\nGOTO no_label\nEND P',
                     'PROGRAM P\nBEGIN\nGOTO inside\nIF TRUE THEN\ninside::\nENDIF\nEND P'):
            with self.subTest(code=code), self.assertRaises(SyntaxError):
                parse_program(code)

    def test_unsupported_call_fails(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM P\nBEGIN\nWRITE (UNKNOWN(1))\nEND P",root)
            with self.assertRaisesRegex(PdlError,'UNKNOWN'):
                p.finish()

    def test_index_error(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM P\nBEGIN\nWRITE ($CRNT_DATA[1].MTR_CURR[5])\nEND P",root)
            with self.assertRaisesRegex(PdlError,'индекс'):
                p.finish()

    def test_infinite_loop_yields(self):
        with tempfile.TemporaryDirectory() as root:
            p = Plant("PROGRAM P\nBEGIN\nWHILE TRUE DO\nENDWHILE\nEND P",root)
            for _ in range(500): p.step()
            self.assertEqual(p.vm.steps,1000)
            self.assertFalse(p.vm.finished)
            p.vm.steps = 1_000_000
            with self.assertRaises(PdlError):
                p.step()


if __name__ == '__main__':
    unittest.main()
