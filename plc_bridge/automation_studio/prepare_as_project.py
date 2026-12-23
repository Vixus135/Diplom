"""Prepare a NEW OFFLINE COPY of the user's existing rebelS1 AS project.

Copies original .apj, Logical, Physical; adds only the Telemetry program and
two unmapped diagnostic BOOL declarations. Does not assign a task, touch the
original, change hardware/IO mapping, build, download or connect to a PLC.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

AS_PACKAGE_NS = "http://br-automation.co.at/AS/Package"
FILES = ("ANSIC.prg", "Main.c", "Variables.var",
         "br_telemetry_frame.c", "br_telemetry_frame.h")
DECLARATIONS = (
    "    comau_link_ok : BOOL := FALSE; (* map read-only IF3 LinkOk *)",
    "    comau_module_ok : BOOL := FALSE; (* map read-only node ST146 ModuleOk *)",
)


def _read_utf8(path):
    data = path.read_bytes()
    # Preserve the Automation Studio BOM and the original newline convention.
    encoding = "utf-8-sig" if data.startswith(b"\xef\xbb\xbf") else "utf-8"
    text = data.decode(encoding)
    newline = "\r\n" if "\r\n" in text else "\n"
    return text, encoding, newline


def _check_no_links(path):
    # Copy only regular project source trees, never follow source symlinks.
    for entry in (path, *path.rglob("*")):
        if entry.is_symlink() or getattr(entry, "is_junction", lambda: False)():
            raise ValueError(f"source contains a link/junction; inspect manually: {entry}")


def _insert_package(package):
    root = ET.fromstring(package)
    ns = "{" + AS_PACKAGE_NS + "}"
    if root.tag != ns + "Package":
        raise ValueError("unexpected Logical/Package.pkg format")
    objects = root.find(ns + "Objects")
    if objects is None:
        raise ValueError("Logical/Package.pkg has no Objects")
    if any((child.text or "").strip().casefold() == "telemetry" for child in objects):
        raise ValueError("Telemetry is already in Logical View; do not overwrite")
    if package.count("</Objects>") != 1:
        raise ValueError("package closing tag is ambiguous; use manual import")
    # Keep AS processing instructions, namespaces, other objects, BOM and spacing.
    out = package.replace("  </Objects>",
                          '    <Object Type="Program" Language="ANSIC">Telemetry</Object>'
                          + ("\r\n" if "\r\n" in package else "\n") + "  </Objects>", 1)
    if out == package:
        raise ValueError("package indentation differs; use manual import")
    result = ET.fromstring(out)
    result_objects = result.find(ns + "Objects")
    if not any((o.text or "").strip() == "Telemetry" for o in result_objects):
        raise ValueError("could not insert Telemetry")
    return out


def _insert_globals(text, newline):
    # Require the known existing inputs; do not create or remap raw variables.
    for i in range(1, 5):
        if not re.search(rf"(?im)^\s*comau_j{i}_raw\s*:\s*DINT\b", text):
            raise ValueError(f"missing comau_j{i}_raw : DINT; verify the project version")
    if re.search(r"(?im)^\s*comau_(link|module)_ok\s*:", text):
        raise ValueError("diagnostic variables already exist; do not overwrite")
    # The reviewed project has a final normal VAR block (not VAR CONSTANT).
    matches = list(re.finditer(r"(?im)^[ \t]*VAR(?:[ \t]+[^\r\n]*)?[ \t]*\r?$", text))
    ends = list(re.finditer(r"(?im)^[ \t]*END_VAR[ \t]*\r?$", text))
    if not matches or not ends or matches[-1].group().strip().upper() != "VAR":
        raise ValueError("last Global.var block is not ordinary VAR")
    end = ends[-1].start()
    if end <= matches[-1].end() or text[ends[-1].end():].strip():
        raise ValueError("unexpected Global.var end; use manual import")
    return text[:end] + newline.join(DECLARATIONS) + newline + text[end:]


def prepare(source, destination, module_root=None):
    raw_source, raw_destination = Path(source), Path(destination)
    if raw_source.is_symlink() or raw_destination.is_symlink():
        raise ValueError("source/destination must not be a symlink")
    source = raw_source.resolve(strict=True)
    destination = raw_destination.resolve()
    module_root = Path(module_root or Path(__file__).resolve().parent)
    if destination.exists() or destination == source or source in destination.parents:
        raise ValueError("choose a new destination outside the original project")
    if not destination.parent.is_dir():
        raise ValueError("destination parent directory must already exist")
    apj = source / "rebelS1.apj"
    logical, physical = source / "Logical", source / "Physical"
    package, globals_file = logical / "Package.pkg", logical / "Global.var"
    if not all(p.is_file() for p in (apj, package, globals_file)):
        raise ValueError("select the original rebelS1 folder containing rebelS1.apj and Logical")
    configuration = physical / "Config_rebelS" / "X20CP1382_RT"
    if not all((configuration / name).is_file() for name in ("Cpu.sw", "IoMap.iom")):
        raise ValueError("expected rebelS1 X20CP1382_RT software/I/O configuration not found")
    if not (logical / "Libraries" / "AsUDP").is_dir():
        raise ValueError("expected AsUDP library not found")
    if (logical / "Telemetry").exists():
        raise ValueError("Telemetry already exists in original; use the existing project")
    for p in (apj, logical, physical):
        _check_no_links(p)
    module = module_root / "Telemetry"
    if not all((module / name).is_file() for name in FILES):
        raise ValueError("extract the complete Telemetry module first")
    pkg_text, pkg_enc, _ = _read_utf8(package)
    glob_text, glob_enc, glob_nl = _read_utf8(globals_file)
    pkg_new = _insert_package(pkg_text)
    glob_new = _insert_globals(glob_text, glob_nl)
    # Copy only the original AS source project, not stale generated binaries,
    # Temp, IDE locks or user .set settings. Original library source/binaries
    # inside Logical are preserved. No task, mapping or hardware mutation.
    with tempfile.TemporaryDirectory(prefix="rebelS1-offline-", dir=destination.parent) as tmp:
        staged = Path(tmp) / "project"
        staged.mkdir()
        shutil.copy2(apj, staged / apj.name)
        shutil.copytree(logical, staged / "Logical")
        shutil.copytree(physical, staged / "Physical")
        (staged / "Logical" / "Package.pkg").write_bytes(pkg_new.encode(pkg_enc))
        (staged / "Logical" / "Global.var").write_bytes(glob_new.encode(glob_enc))
        target = staged / "Logical" / "Telemetry"
        target.mkdir()
        for name in FILES:
            shutil.copy2(module / name, target / name)
        if destination.exists():
            raise ValueError("destination already exists; no files overwritten")
        # A nonempty destination cannot be silently overwritten by rename.
        staged.rename(destination)
    return destination / apj.name


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", help="original folder containing rebelS1.apj")
    p.add_argument("destination", help="new, nonexisting offline copy directory")
    args = p.parse_args(argv)
    try:
        apj = prepare(args.source, args.destination)
    except (OSError, ValueError, ET.ParseError) as exc:
        print(f"Preparation stopped: {exc}", file=sys.stderr)
        return 2
    print(f"Prepared OFFLINE project: {apj}")
    print("Telemetry is visible in Logical View, but UNASSIGNED and default-disabled.")
    print("I/O mapping and task assignment remain manual. Build only; do not Transfer.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
