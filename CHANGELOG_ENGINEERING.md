# Engineering change log

## 2026-12-11

- Replaced the unsupported empirical J3 visual mapping with a signed 1:1 controller-to-metre mapping over `-50 ... +150 mm`.
- Added `j3_visual_offset_m()` and explicit J3 calibration constants to `pril.py`.
- Corrected the J3 sign against the COMAU Rebel-S6 service manual: `-50 mm` is down and `+150 mm` is up.
- Added a `ros2_control` integration boundary based on the repository pattern used in `ros2_control_demos`: separate Xacro macro, explicit command/state interfaces, controller-manager YAML and mock hardware.
- Kept the integration mock/read-only. No physical R1C-4 command transport was added.
- Added dependency-free regression checks for J3 endpoints and removal of the old `0.74 / 133 mm` mapping.

The supplied endpoint STL files in the source bundle have identical vertex geometry. The J3 mapping therefore remains a documented calibration default, not a metrology result.
