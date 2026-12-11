# ros2_control integration boundary

This directory follows the structure used by `ros2_control_demos`: a separate `<ros2_control>` Xacro block, explicit command/state interfaces, a controller-manager configuration, and a mock hardware plugin for integration tests.

The current plugin is `mock_components/GenericSystem`. It is intentionally not a Comau R1C-4 driver and must not be connected to a physical robot. The production adapter should implement `hardware_interface::SystemInterface` with the R1C-4 read-only transport first, publish raw controller timestamps and quality, and expose command interfaces only after command arbitration and the safety chain have been validated.

The joint units are ROS SI units:

- A1/A2/A4: radians;
- A3: metres, with the controller mapping `-50 ... +150 mm` represented as `-0.050 ... +0.150 m`.

Recommended bring-up order:

1. Validate the Xacro and joint limits with `check_urdf` and the ros2_control parser.
2. Start only `joint_state_broadcaster` with `mock_components/GenericSystem`.
3. Verify `/joint_states`, TF, limit handling and data timestamps.
4. Add a read-only R1C-4 adapter and compare its state against the mock path.
5. Keep `ForwardCommandController` disabled for physical hardware until command authorization, mode selection, E-stop, STO and fault reset are reviewed.
