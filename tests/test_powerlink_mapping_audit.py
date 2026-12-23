from pathlib import Path
import tempfile
import unittest

from tools.audit_powerlink_mapping import audit, number


def xml(mapping_count):
    def obj(index, count):
        return f'''<Object index="{index}"><SubObject subIndex="00" defaultValue="{count}"/>
        <SubObject subIndex="01" defaultValue="0x0008000000002014"/>
        <SubObject subIndex="02" defaultValue="0x0020000800002015"/></Object>'''
    return '<root xmlns="urn:test">' + obj("1600", "2") + obj("1A00", mapping_count) + '</root>'


class PdoAuditTest(unittest.TestCase):
    def check(self, data):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "device.xdd"
            path.write_text(data)
            before = path.read_bytes()
            r = audit(path)
            self.assertEqual(before, path.read_bytes())
            return r

    def test_hex_decimal_distinct(self):
        self.assertEqual(number("19"), 19)
        self.assertEqual(number("0x19"), 25)

    def test_count_mismatch(self):
        report = self.check(xml("0x19"))
        self.assertTrue(report["issues_present"])
        self.assertEqual(report["mappings"][1]["declared_entries"], 25)
        self.assertEqual(report["mappings"][1]["listed_entries"], 2)

    def test_no_issue_and_bit_decode(self):
        r = self.check(xml("0x2"))
        self.assertFalse(r["issues_present"])
        self.assertEqual(r["mappings"][1]["mapped_extent_bytes"], 5)
        self.assertEqual(r["mappings"][1]["entries"][1]["object"], "0x2015")
        self.assertEqual(r["mappings"][1]["entries"][1]["bit_length"], 32)
        self.assertEqual(r["mappings"][1]["entries"][1]["bit_offset"], 8)

    def test_overlap(self):
        r = self.check(xml("2").replace("0x0020000800002015", "0x0020000000002015"))
        self.assertTrue(r["issues_present"])

    def test_duplicate_subindex(self):
        r = self.check(xml("2").replace('subIndex="02"', 'subIndex="01"'))
        self.assertTrue(r["issues_present"])


if __name__ == "__main__":
    unittest.main()
