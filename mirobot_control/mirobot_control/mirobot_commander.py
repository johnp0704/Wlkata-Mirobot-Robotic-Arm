#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import time



class MirobotSender(Node):
    def __init__(self):
        super().__init__("mirobot_sender")

        # WRITE YOUR PUBLISHER HERE TO PUBLISH JOINTS
        self.joint_pub = self.create_publisher(Float64MultiArray, "/mirobot/command_joints", 10)

        self.get_logger().info("Sender Node Ready.")

    def send_joints(self, joints):
        """
        joints: list of 6 floats (radians)
        """
        # WRITE YOUR PUBLISHING CODE HERE TO PUBLISH JOINTS
        msg = Float64MultiArray()
        msg.data = joints
        self.joint_pub.publish(msg)
        pass


def main(args=None):
    rclpy.init(args=args)
    sender = MirobotSender()

    # [J1, J2, J3, J4, J5, J6]
    home_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    pose_A = [0.5, -0.2, 0.2, 0.0, 0.0, 0.0]
    pose_B = [-0.5, 0.3, 0.5, 0.0, 0.0, 0.0]

    try:
        sender.send_joints(home_pose)
        time.sleep(2) #generally bad practice, but this node never listens for anything, so it's fine
        sender.send_joints(pose_A)
        time.sleep(2)
        sender.send_joints(pose_B)
        time.sleep(2)
    except KeyboardInterrupt:
        pass
    finally:
        sender.destroy_node()
        rclpy.shutdown()
        pass


if __name__ == "__main__":
    main()
