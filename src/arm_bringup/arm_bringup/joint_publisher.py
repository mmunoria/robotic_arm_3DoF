import rclpy 
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

def filter_lift_joint(angle):
    if (angle > 0.0):
        return float(0.00)
    else:
        return angle

class JointStatePublisher(Node):

    def __init__(self):
        super().__init__("joint_publisher")

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.start_time = self.get_clock().now()

        self.timer = self.create_timer(0.02, self.publish_joint_states)

        self.get_logger().info("Simple Joint publisher started")

    def publish_joint_states(self):
        now = self.get_clock().now()
        t = (now - self.start_time).nanoseconds / 1e9

        msg = JointState()
        msg.header.stamp = now.to_msg()

        msg.name = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint"
        ]

        msg.position = [
            0.8 * math.sin(t),
            filter_lift_joint(0.6 * math.sin(0.7 * t)),
            0.8 * math.sin(1.2 * t)
        ]

        msg.velocity = []
        msg.effort = []

        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = JointStatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
