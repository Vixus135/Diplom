import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointStatePublisher(Node):
    def __init__(self):
        super().__init__("joint_state_smoke_test")

        self.publisher = self.create_publisher(
            JointState,
            "/comau/mock_joint_states",
            10,
        )

        self.timer = self.create_timer(0.1, self.publish_state)
        self.t = 0.0

    def publish_state(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()

        message.name = [
            "joint_a1",
            "joint_a2",
            "joint_a3",
            "joint_a4",
        ]

        # ROS units:
        # joint_a1, joint_a2, joint_a4 — radians
        # joint_a3 — metres
        message.position = [
            0.4 * math.sin(self.t),
            0.3 * math.cos(self.t),
            0.05 + 0.03 * math.sin(self.t),
            0.8 * math.sin(self.t * 0.7),
        ]

        # No torque/velocity sensor in this synthetic publisher.
        message.velocity = []
        message.effort = []

        self.publisher.publish(message)
        self.t += 0.1

    def destroy_node(self):
        self.get_logger().info("Stopping joint state smoke test")
        super().destroy_node()


def main():
    rclpy.init()
    node = JointStatePublisher()

    try:
        node.get_logger().info("Publishing MOCK data on /comau/mock_joint_states (no hardware)")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
