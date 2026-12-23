"""Read-only, offline audit of PDO mapping entries in a COMAU XDD/AS .ext file."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def number(value):
    # XDD uses both decimal (19) and explicitly hexadecimal (0x19).
    return int(value, 16 if value.lower().startswith("0x") else 10)


def local_name(node):
    return node.tag.split("}")[-1]


def audit(path):
    root = ET.parse(path).getroot()
    results = []
    for index in ("1600", "1A00"):
        objects = [node for node in root.iter()
                   if local_name(node) == "Object"
                   and node.get("index", "").upper().removeprefix("0X") == index]
        if len(objects) != 1:
            raise ValueError(f"expected exactly one mapping object {index}, got {len(objects)}")
        rows = [node for node in objects[0] if local_name(node) == "SubObject"]
        counts = [node for node in rows if int(node.get("subIndex", "-1"), 16) == 0]
        if len(counts) != 1:
            raise ValueError(f"{index}: missing or duplicate subindex 00")
        declared_text = counts[0].attrib["defaultValue"]
        declared = number(declared_text)
        entries = []
        for node in rows:
            sub = int(node.attrib["subIndex"], 16)
            if sub == 0:
                continue
            value = number(node.attrib["defaultValue"])
            if not 0 <= value < 2**64:
                raise ValueError(f"{index}: entry {sub} not uint64")
            entries.append({"subindex": sub, "object": f"0x{value & 0xFFFF:04X}",
                            "object_subindex": (value >> 16) & 0xFFFF,
                            "bit_offset": (value >> 32) & 0xFFFF,
                            "bit_length": (value >> 48) & 0xFFFF})
        issues = []
        if declared != len(entries):
            issues.append(f"declared {declared} entries but {len(entries)} are listed")
        if sorted(e["subindex"] for e in entries) != list(range(1, len(entries) + 1)):
            issues.append("non-contiguous or duplicate mapping subindices")
        end = 0
        for e in sorted(entries, key=lambda a: a["bit_offset"]):
            if not e["bit_length"]:
                issues.append(f"{e['object']}: zero bit length")
            if e["bit_offset"] < end:
                issues.append(f"{e['object']}: overlap")
            end = max(end, e["bit_offset"] + e["bit_length"])
        results.append({"index": f"0x{index}", "declared_literal": declared_text,
                        "declared_entries": declared, "listed_entries": len(entries),
                        "mapped_extent_bytes": (end + 7) // 8,
                        "issues": issues, "entries": entries})
    return {"source": str(path), "mappings": results,
            "issues_present": any(r["issues"] for r in results),
            "warning": "Static description only. Does not read the controller or establish a cause of link failure."}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path, help="local XDD or Automation Studio .ext XML")
    args = parser.parse_args(argv)
    try:
        report = audit(args.file)
    except (OSError, ET.ParseError, ValueError, KeyError) as exc:
        print(f"Audit failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(report, indent=2))
    return 1 if report["issues_present"] else 0


if __name__ == "__main__":
    sys.exit(main())
