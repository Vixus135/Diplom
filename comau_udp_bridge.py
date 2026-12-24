"""ROS 2 read-only UDP receiver. Default is isolated mock; no commands."""
import argparse
import json
import time

from comau_telemetry import (PORT, JOINT_NAMES, TelemetryGate, UDPReceiver,
                             load_real_calibration)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("mock", "real"), default="mock")
    parser.add_argument("--bind")
    parser.add_argument("--source", help="expected PLC Ethernet address")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--calibration", help="human-verified physical calibration JSON")
    args = parser.parse_args()
    mock = args.mode == "mock"
    if mock:
        if args.bind or args.source or args.calibration:
            parser.error("mock is fixed to 127.0.0.1 with separate topics")
        bind, source, calibration = "127.0.0.1", "127.0.0.1", None
    else:
        if not args.bind or not args.source:
            parser.error("real requires explicit --bind and --source IPv4 addresses")
        bind, source = args.bind, args.source
        calibration = load_real_calibration(args.calibration) if args.calibration else None
    gate = TelemetryGate(mock=mock, expected_ip=source, calibration=calibration)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    rclpy.init(args=[])
    receiver = None
    node = None
    try:
        receiver = UDPReceiver(bind, args.port, gate)
        node = Node("comau_mock_udp_bridge" if mock else "comau_udp_bridge")
        state_topic = "/comau/mock_joint_states" if mock else "/joint_states"
        status_topic = "/comau/mock_telemetry_status" if mock else "/comau/telemetry_status"
        state_pub = (node.create_publisher(JointState, state_topic, qos_profile_sensor_data)
                     if gate.calibration is not None else None)
        status_pub = node.create_publisher(String, status_topic, 10)
        pdo_topic = "/comau/mock_pdo_snapshot" if mock else "/comau/pdo_snapshot"
        pdo_pub = node.create_publisher(String, pdo_topic, qos_profile_sensor_data)
        last_pdo_key = None
        last_status = 0.0
        last_state = None

        def tick():
            nonlocal last_status, last_state, last_pdo_key
            positions = receiver.poll()
            now = time.monotonic()
            if positions is not None and state_pub is not None:
                msg = JointState()
                # Packet has no synchronized source time. Mark reception time,
                # not a claimed hardware acquisition timestamp.
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.name = list(JOINT_NAMES)
                msg.position = list(positions)
                msg.velocity = []
                msg.effort = []
                state_pub.publish(msg)
            status = gate.status(now)
            key = (status["session"], status["sequence"])
            if (status["pdo"] is not None and status["state"] == "PDO_DIAGNOSTIC"
                    and key != last_pdo_key):
                # Fresh raw observation, even if LinkOk/ModuleOk false.
                # Not a valid pose, not a command, no synchronized timestamp.
                msg = String()
                msg.data = json.dumps(status, allow_nan=False)
                pdo_pub.publish(msg)
                last_pdo_key = key
            if status["state"] != last_state or now - last_status >= 0.2:
                msg = String()
                msg.data = json.dumps(status, allow_nan=False)
                status_pub.publish(msg)
                last_status, last_state = now, status["state"]

        node.create_timer(0.02, tick)
        node.get_logger().info(f"Receive-only {bind}:{args.port} -> {state_topic}; "
                               f"status={status_topic}")
        if not mock and calibration is None:
            node.get_logger().warning("RAW_ONLY: no physical calibration; no JointState publication")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if receiver is not None:
            receiver.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
