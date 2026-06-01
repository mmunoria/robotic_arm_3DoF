import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from math import pi, cos, sin
import math


class InverseKinematics(Node):

    def __init__(self):
        super().__init__("ik_node")

        ##Robot Dimentions
        self.base_height = 0.08
        self.shoulder_height = 0.10

        self.L1 = 0.60
        self.L2 = 0.40
        self.L3 = 0.12

        self.h = self.base_height + self.shoulder_height
        self.L23 = self.L2 + self.L3

        #joint limits

        self.q1_min = -pi
        self.q1_max = pi

        self.q2_min = -pi / 2.0
        self.q2_max = pi / 2.0

        self.q3_min = -pi / 2.0
        self.q3_max = pi / 2.0


        self.target_sub = self.create_subscription(PoseStamped, "/ik/target_pose", self.target_callback, 10)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)

        self.get_logger().info("Inverse Kinemtics node Started")
        self.get_logger().info("Listerning on /ik/target_pose")

        self.get_logger().info("Publishing joint solution on /joint_states")


        #Joint names
        self.joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint"
        ]

    def target_callback(self, msg:PoseStamped):

        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        solution = self.compute_ik(x, y, z, elbow="down")

        if solution in None:
            self,self.get_logger().warn(f"No valid IK solution for target x={x:.3f}, y={y:.3f}, z={z:.3f}")

            return
        
        q1, q2, q3 = solution

        joint_msg = JointState()

        joint_msg.header.stamp = self.get_clock().now().to_msg()

        joint_msg.position = [q1,q2,q3]
        joint_msg.velocity = []
        joint_msg.effort = []

        self.get_logger().info(f"IK solution: q1={q1:.3f}, q2={q2:.3f}, q3={q3:.3f}")

    def compute_ik(self, x, y,z, elbow="down"):
        """
        Inverse kinematics for the 3-DOF arm.

        Given target position x, y, z in base_link,
        compute q1, q2, q3.

        URDF convention:
        - q1 rotates about +Z
        - q2 rotates about +Y
        - q3 rotates about +Y
        - positive q2/q3 moves the arm downward in Z
        """
        
        #base angle
        q1 = math.atan2(y,x)

        #Computing Plana distance
        r = math.sqrt(x^2 + y^2)

        # Because FK uses:
        # z = h - L1 sin(q2) - L23 sin(q2 + q3)
        # define downward displacement:

        v = self.h - z

        #Distance from shoulder to target
        D = math.sqrt(r^2 + v^2)
         
        min_reach = abs(self.L1 - self.L23)
        max_reach = self.L1 + self.L23

        if D > max_reach:
            self.get_logger().warn(
                f"Target too far. D={D:.3f}, max={max_reach:.3f}"
            )
            return None
        c3 = (r^2 + v^2 - self.L1^2 - self.L23^2) / (2 * self.L1 * self.L23)

        #Numerical Safety

        c3 = max(-1.0,  min(1.0, c3))

        s3_abs = math.sqrt(1.0 - c3^2)

        if elbow == "down":
            s3 = s3_abs
        else:
            s3 = -s3_abs

        q3 = math.atan2(s3, c3)

        #Shoulder Angle

        alpha = math.atan2(v, r)
        beta = math.atan(self.L3 * sin(q3), self.L1 + self.L23 * cos(q3))

        q2 = alpha - beta

        #Joint Limit check

        if not self.inside_limits(q1, self.q1_min, self.q1_max):
            self.get_logger().warn(f"q1 out of limits: {q1:.3f}")
            return None

        if not self.inside_limits(q2, self.q2_min, self.q2_max):
            self.get_logger().warn(f"q2 out of limits: {q2:.3f}")
            return None

        if not self.inside_limits(q3, self.q3_min, self.q3_max):
            self.get_logger().warn(f"q3 out of limits: {q3:.3f}")
            return None

        return q1, q2, q3

    def inside_limits(self, q, q_min, q_max):
        return q_min <= q <= q_max



def main(args=None):
    rclpy.init(args=args)

    node = InverseKinematics()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
