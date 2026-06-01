import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from math import cos, sin

class ForwardKinematics(Node):

    def __init__(self):
        super().__init__("fk_node")

        ##Robot Dimentions
        self.base_height = 0.08
        self.shoulder_height = 0.10

        self.L1 = 0.60
        self.L2 = 0.40
        self.L3 = 0.12

        self.height = self.base_height + self.shoulder_height
        self.L23 = self.L2 + self.L3


        #Joint names
        self.joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint"
        ]

        self.pose_pub = self.create_publisher(PoseStamped, "fk/en_effoctor_pose" ,10)
        self.joint_sub = self.create_subscription(JointState,"/joint_states", self.joint_state_callback,10)

        self.get_logger().info("Foward Kinematics node started")

    def joint_state_callback(self, msg:JointState):

        joint_map = {}

        for name, position, in zip(msg.name, msg.position):
            joint_map[name] = position

        missing_joints = [
            joint for joint in self.joint_names
            if joint not in joint_map
        ]

        if missing_joints:
            self.get_logger().warn(
                f"Missing joints in /joint_statess: {missing_joints}"
            )

        q1 = joint_map[self.joint_names[0]]
        q2 = joint_map[self.joint_names[1]]
        q3 = joint_map[self.joint_names[2]]

        x, y, z, qx, qy,qz,qw  = self.compute_fk(q1, q2,q3)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "base_link"

        pose_msg.pose.position.x = x
        pose_msg.pose.position.y = y
        pose_msg.pose.position.z = z

        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw

        self.pose_pub.publish(pose_msg)

    def compute_fk(self,q1,q2,q3):

        #effective forearm + wrist length
        L23 = self.L23

        #horizontal reach from shoulder axis
        r = self.L1 * cos(q2) + L23 * cos(q2 + q3)

        #position in base_link
        x = r * cos(q1)
        y = r * sin(q1)
        z = self.height - self.L1 * sin(q2) - L23 * sin(q2 + q3)

        #Orientation
        #R = Rz(q1) * Ry(q2 + q3)

        yaw = q1 
        pitch = q2 + q3

        cy = cos(yaw / 2.0)
        sy = sin(yaw / 2.0)
        cp = cos(pitch / 2.0)
        sp = sin(pitch / 2.0)

        #Quaternion for Rz(yaw) * Ry(pitch)

        qx = -sy * sp
        qy = cy * sp 
        qz = sy * cp
        qw = cy * cp


        return x, y, z , qx, qy, qz, qw


def main(args=None):
    rclpy.init(args=args)

    node = ForwardKinematics()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
