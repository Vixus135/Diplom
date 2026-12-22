"""Dependency-free validation for the checked-in ros2_control boundary.

Run with `pixi run ros2-control-check` from PowerShell or any supported shell.
It intentionally validates only the checked-in XML/YAML contract; it does not
claim that a physical R1C-4 transport is available.
"""
from pathlib import Path
import re
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
XACRO = ROOT / "ros2_control" / "rebel_s6.ros2_control.xacro"
CONTROLLERS = ROOT / "ros2_control" / "rebel_s6_controllers.yaml"
EXPECTED_JOINTS = ["joint_a1", "joint_a2", "joint_a3", "joint_a4"]


def main() -> int:
    ET.parse(XACRO)
    xacro_text = XACRO.read_text(encoding="utf-8")
    yaml_text = CONTROLLERS.read_text(encoding="utf-8")

    missing_xml = [name for name in EXPECTED_JOINTS if f'name="{name}"' not in xacro_text]
    missing_yaml = [name for name in EXPECTED_JOINTS if not re.search(rf"^\s+-\s+{name}\s*$", yaml_text, re.MULTILINE)]
    if missing_xml or missing_yaml:
        raise SystemExit(f"Invalid joint contract: XML={missing_xml}, YAML={missing_yaml}")

    if "mock_components/GenericSystem" not in xacro_text:
        raise SystemExit("The checked-in test configuration must remain mock/read-only")
    if "forward_command_controller/ForwardCommandController" not in yaml_text:
        raise SystemExit("ForwardCommandController is missing")

    print(f"OK: {XACRO.relative_to(ROOT)}")
    print(f"OK: {CONTROLLERS.relative_to(ROOT)}")
    print("OK: four joints, mock hardware boundary, and position controller are present")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
