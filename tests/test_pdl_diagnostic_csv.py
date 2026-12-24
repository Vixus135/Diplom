import tempfile
import unittest

from pdl_runtime import Machine, RunLogs, Snapshot, parse_program


class DiagnosticCSV(unittest.TestCase):
    def execute(self, body):
        source = f"""PROGRAM diagnostic PROG_ARM = 1
VAR
 log : INTEGER
 actual : JOINTPOS
BEGIN
 actual := ARM_JNTP(1)
 OPEN FILE log ('test.csv','w')
 {body}
 CLOSE FILE log
END diagnostic"""
        with tempfile.TemporaryDirectory() as root:
            logs = RunLogs(root, lambda message: None)
            vm = Machine(parse_program(source), logs)
            try:
                vm.tick(.001, Snapshot((20., -100., 60., 0.), (.1,)*4), False,
                        lambda _: self.fail("unexpected motion"))
                self.assertTrue(vm.finished)
                return (logs.directory / "test.csv").read_text().splitlines()
            finally:
                logs.close_all()

    def test_identity(self):
        names = ["RB_NAME", "RB_MODEL", "RB_FAMILY", "RB_VARIANT", "RB_STATE",
                 "ARM_SPD_OVR", "ARM_ACC_OVR", "ARM_DEC_OVR"]
        fields = ["$ARM_DATA[1]." + key for key in names] + [
            "$NUM_JNT_AXES", "$NUM_AUX_AXES", "$RBT_CNFG", "$CRNT_DATA[1].ARM_SIMU"]
        rows = self.execute("WRITE log ('SECTION,FIELD,VALUE', NL)\n" + "\n".join(
            f"WRITE log ('CONFIG,{field},', {field}, NL)" for field in fields))
        self.assertEqual(len(rows), 13)
        self.assertEqual([r.split(",")[-1] for r in rows[1:]],
                         ["COMAU Rebel-S6 (SIM)"] + ["N/A"]*7 + ["4","0","N/A","True"])

    def test_multiline(self):
        self.assertEqual(self.execute("""WRITE log ('Cycle,Point,J1,J2,J3,J4', NL)
WRITE log (1, ',', 1, ',', actual[1], -- )
           ',', actual[2], ',', actual[3],
           ',', actual[4], NL)
WRITE log ('--(', NL)"""), ["Cycle,Point,J1,J2,J3,J4","1,1,20,-100,60,0","--("])

    def test_unclosed(self):
        with self.assertRaisesRegex(SyntaxError, "3:"):
            parse_program("PROGRAM bad\nBEGIN\nWRITE ('x',\n NL\nEND bad")

    def test_examples(self):
        import csv
        from pathlib import Path
        folder = Path(__file__).resolve().parents[1] / "for progs"
        for stem, count, width in [("repeatability_joints_sim", 30, 6),
                                   ("robot_full_diagnostic_sim", 96, 19)]:
            with self.subTest(stem=stem), tempfile.TemporaryDirectory() as root:
                logs = RunLogs(root, lambda message: None)
                vm = Machine(parse_program((folder/(stem+".pdl")).read_text()), logs)
                q = (0.,)*4

                def submit(move):
                    nonlocal q
                    q = move.goal
                    self.assertTrue(-50 <= q[2] <= 150)

                try:
                    for _ in range(5000):
                        vm.tick(.05, Snapshot(q, (-1., .2, .3, .4)), False, submit)
                        if vm.finished:
                            break
                    self.assertTrue(vm.finished)
                finally:
                    logs.close_all()
                rows = list(csv.reader((logs.directory/(stem+".csv")).read_text().splitlines()))
                data = [row for row in rows if row and row[0].isdigit()]
                self.assertEqual(len(data), count)
                self.assertTrue(all(len(row) == width for row in data))
                if width == 19:
                    self.assertEqual([row[1] for row in data[:12:4]], ["P1","P2","REF"])
                    self.assertEqual(data[0][10:14], ["-1","0.2","0.3","0.4"])
