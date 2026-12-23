from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from plc_bridge.automation_studio.prepare_as_project import prepare, FILES


PACKAGE = """<?xml version="1.0" encoding="utf-8"?>
<?AutomationStudio Version=4.5.2.102?>
<Package Version="1.00.0" xmlns="http://br-automation.co.at/AS/Package">
  <Objects>
    <Object Type="File" Description="Global data types">Global.typ</Object>
    <Object Type="File" Description="Global variables">Global.var</Object>
    <Object Type="Package" Description="Global libraries">Libraries</Object>
    <Object Type="Program" Language="ANSIC">Sensor_reading</Object>
    <Object Type="Program" Language="ANSIC">Communication</Object>
  </Objects>
</Package>"""
GLOBAL = """VAR
    Robot : FBComauRobot;
END_VAR
VAR CONSTANT
    laserCoef : REAL := 8965.48;
END_VAR
VAR
    comau_j1_raw : DINT := 0;
    comau_j2_raw : DINT := 0;
    comau_j3_raw : DINT := 0;
    comau_j4_raw : DINT := 0;
END_VAR
"""


class PrepareASTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.original = self.root / "rebelS1"
        self.copy = self.root / "rebelS1_review"
        self.logical = self.original / "Logical"
        self.physical = self.original / "Physical" / "Config_rebelS" / "X20CP1382_RT"
        self.physical.mkdir(parents=True)
        (self.logical / "Libraries" / "AsUDP").mkdir(parents=True)
        (self.logical / "Communication").mkdir()
        (self.logical / "Communication" / "Main.c").write_bytes(b"old communication")
        (self.original / "rebelS1.apj").write_bytes(b"original AS project")
        (self.logical / "Package.pkg").write_bytes(PACKAGE.encode("utf-8-sig"))
        (self.logical / "Global.var").write_bytes(GLOBAL.encode())
        (self.physical / "Cpu.sw").write_bytes(b"unchanged tasks")
        (self.physical / "IoMap.iom").write_bytes(b"unchanged I/O")
        (self.original / "Binaries").mkdir()
        (self.original / "Binaries" / "old.br").write_bytes(b"do not include")

    def snapshot(self):
        return {p.relative_to(self.original): p.read_bytes()
                for p in self.original.rglob("*") if p.is_file()}

    def test_prepare_preserves_original_and_all_hardware(self):
        before = self.snapshot()
        result = prepare(self.original, self.copy)
        self.assertEqual(result, self.copy / "rebelS1.apj")
        self.assertEqual(before, self.snapshot())
        for p, data in before.items():
            if p.parts[0] == "Binaries" or str(p).endswith(("Package.pkg", "Global.var")):
                continue
            self.assertEqual((self.copy / p).read_bytes(), data)
        self.assertFalse((self.copy / "Binaries").exists())
        self.assertFalse((self.original / "Logical" / "Telemetry").exists())
        self.assertTrue(all((self.copy / "Logical" / "Telemetry" / name).is_file()
                            for name in FILES))
        actual_text = (self.copy / "Logical" / "Global.var").read_text()
        self.assertIn("comau_link_ok : BOOL := FALSE", actual_text)
        self.assertIn("comau_module_ok : BOOL := FALSE", actual_text)
        root = ET.parse(self.copy / "Logical" / "Package.pkg").getroot()
        self.assertIn("Telemetry", [x.text for x in root.iter()])

    def test_bom_and_crlf_preserved(self):
        for path, contents in ((self.logical / "Package.pkg", PACKAGE),
                               (self.logical / "Global.var", GLOBAL)):
            path.write_bytes(contents.replace("\n", "\r\n").encode("utf-8-sig"))
        prepare(self.original, self.copy)
        for name in ("Package.pkg", "Global.var"):
            data = (self.copy / "Logical" / name).read_bytes()
            self.assertTrue(data.startswith(b"\xef\xbb\xbf"))
            self.assertNotIn(b"\n", data.replace(b"\r\n", b""))

    def test_refuse_existing_destination(self):
        self.copy.mkdir()
        (self.copy / "keep").write_text("keep")
        with self.assertRaises(ValueError):
            prepare(self.original, self.copy)
        self.assertEqual((self.copy / "keep").read_text(), "keep")

    def test_refuse_destination_inside_source(self):
        with self.assertRaises(ValueError):
            prepare(self.original, self.original / "inside")
        self.assertFalse((self.original / "inside").exists())

    def test_refuse_modified_global_contract(self):
        path = self.logical / "Global.var"
        path.write_text(GLOBAL.replace("comau_j3_raw", "j3_other"))
        with self.assertRaises(ValueError):
            prepare(self.original, self.copy)
        self.assertFalse(self.copy.exists())

    def test_refuse_duplicate_telemetry_and_flags(self):
        (self.logical / "Telemetry").mkdir()
        with self.assertRaises(ValueError):
            prepare(self.original, self.copy)
        (self.logical / "Telemetry").rmdir()
        path = self.logical / "Global.var"
        path.write_text(GLOBAL.replace("    comau_j4_raw", "    comau_link_ok : BOOL;\n    comau_j4_raw"))
        with self.assertRaises(ValueError):
            prepare(self.original, self.copy)
        self.assertFalse(self.copy.exists())


if __name__ == "__main__":
    unittest.main()
