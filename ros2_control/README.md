# ros2_control integration boundary

This directory follows the structure used by `ros2_control_demos`: a separate `<ros2_control>` Xacro block, explicit command/state interfaces, a controller-manager configuration, and a mock hardware plugin for integration tests.

The current plugin is `mock_components/GenericSystem`. It is intentionally not a Comau R1C-4 driver and must not be connected to a physical robot. The production adapter should implement `hardware_interface::SystemInterface` with the R1C-4 read-only transport first, publish raw controller timestamps and quality, and expose command interfaces only after command arbitration and the safety chain have been validated.

The joint units are ROS SI units:

- A1/A2/A4: radians;
- A3: metres, with the controller mapping `-50 ... +150 mm` represented as `-0.050 ... +0.150 m`.

## Windows and Pixi

The supported Windows setup uses Pixi and RoboStack Humble. It does not require
`apt`, `/opt/ros`, Bash, Docker, or a system ROS installation.

From Windows PowerShell:

```powershell
winget install prefix-dev.pixi
pixi install
pixi run ros2-control-check
```

The manifest targets `win-64` and pins the ROS distribution family through the
`robostack-humble` channel. Pixi must generate or refresh `pixi.lock` on a
machine where Pixi is installed. The Linux audit sandbox used for this review
does not contain the Pixi executable, so lock regeneration and a native Windows
install were not executed here.

Recommended bring-up order:

1. Validate the Xacro and joint limits with `check_urdf` and the ros2_control parser.
2. Start only `joint_state_broadcaster` with `mock_components/GenericSystem`.
3. Verify `/joint_states`, TF, limit handling and data timestamps.
4. Add a read-only R1C-4 adapter and compare its state against the mock path.
5. Keep `ForwardCommandController` disabled for physical hardware until command authorization, mode selection, E-stop, STO and fault reset are reviewed.

The checked-in Xacro uses `mock_components/GenericSystem` for configuration
validation only. It is not a production Windows driver and it does not send
commands to the R1C-4 controller.

The desktop application exposes three visible runtime states: `SIMULATION`,
`REAL ROBOT (READ-ONLY)`, and `REAL ROBOT (SUPERVISED COMMAND — LOCKED)`. The
third state is an architectural boundary only; it starts no physical command
publisher and keeps Servo On blocked until a reviewed R1C-4 adapter and safety
chain exist. SCADA views are implemented in `scada_system.py` and label model
estimates as `SIMULATED` while unavailable controller telemetry is `UNKNOWN`.

See `docs/ros2_comau_rebel_s6_connection_guide.md` for the Windows/Pixi bring-up
sequence, teach-pendant checks, local-network topology, and the conditions for a
future read-only adapter.
