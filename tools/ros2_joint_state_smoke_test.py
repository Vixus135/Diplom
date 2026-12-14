import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointStatePublisher(Node):
    def __init__(self):
        super().__init__("joint_state_smoke_test")

        self.publisher = self.create_publisher(
            JointState,
            "/joint_states",
            10,
        )

        self.timer = self.create_timer(0.1, self.publish_state)
        self.angle = 0.0

    def publish_state(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()

        message.name = [
            "joint_a1",
            "joint_a2",
            "joint_a3",
            "joint_a4",
        ]

        message.position = [
            self.angle,
            -0.5,
            0.05,
            1.0,
        ]

        message.velocity = [0.0, 0.0, 0.0, 0.0]
        message.effort = [0.0, 0.0, 0.0, 0.0]

        self.publisher.publish(message)

        self.angle += 1
        if self.angle > 10:
            self.angle = 0.0


def main():
    rclpy.init()
    node = JointStatePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()