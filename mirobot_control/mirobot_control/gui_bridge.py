#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from ament_index_python.packages import get_package_share_directory
import os
import ikpy.chain
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


class GuiBridge(Node):
    def __init__(self):
        super().__init__("gui_bridge")

        # TASK 1: LOAD ROBOT MODEL (URDF)
        # Use get_package_share_directory to find "mirobot_description"
        urdf_file_name = 'mirobot_description.urdf'
        urdf = os.path.join(get_package_share_directory('mirobot_description'), 'urdf', urdf_file_name)
        # Load the chain using ikpy.chain.Chain.from_urdf_file()
        self.chain = ikpy.chain.Chain.from_urdf_file(urdf)

        # TASK 2: SETUP COMMUNICATION
        # Create a Subscriber to Joint States from GUI (NOTE: You should subscribe to a different topic than the real robot to avoid conflicts, you can remap the topic when running joint state publisher gui)
        self.subscription = self.create_subscription(JointState, "/gui/joint_state", self.listener_callback, 10)
        
        # Create a Publisher to Robot Driver
        self.joint_pub = self.create_publisher(Float64MultiArray, "/mirobot/command_joints", 10)

        self.get_logger().info("GUI Bridge with FK Feedback Started.")

    def rotation_matrix_to_euler(self, R):
        """
        Helper: Converts a 3x3 Rotation Matrix to Euler Angles (Roll, Pitch, Yaw).
        """
        sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        singular = sy < 1e-6

        if not singular:
            x = math.atan2(R[2, 1], R[2, 2])
            y = math.atan2(-R[2, 0], sy)
            z = math.atan2(R[1, 0], R[0, 0])
        else:
            x = math.atan2(-R[1, 2], R[1, 1])
            y = math.atan2(-R[2, 0], sy)
            z = 0

        return [math.degrees(x), math.degrees(y), math.degrees(z)]

    def listener_callback(self, msg):
        # TASK 3: BRIDGE THE MESSAGE
        # The GUI sends a JointState message (msg.position).
        # Create the new message, populate .data, and publish it.
        js_msg = Float64MultiArray()
        js_msg.data = msg.position
        self.joint_pub.publish(js_msg)
        

        # TASK 4: CALCULATE FORWARD KINEMATICS
        # Use self.chain.forward_kinematics() to get the 4x4 transformation matrix.
        # Note: You might need to prepend 0.0 to the joints list to account for the base link.
        transf_mat = self.chain.forward_kinematics([0.0] + list(msg.position))

        # TASK 5: EXTRACT & PRINT
        # Extract X, Y, Z from the matrix (Index [0,3], [1,3], [2,3])
        X = float(transf_mat[0,3])
        Y = float(transf_mat[1,3])
        Z = float(transf_mat[2,3])
        # Use the helper function above to get rotation.
        rotations = self.rotation_matrix_to_euler(transf_mat[0:3, 0:3]) #list, [roll, pitch, yaw]
        # Log the result to the console.
        self.get_logger().info(f"Positions = [{X}, {Y}, {Z}]")
        self.get_logger().info(f"Rotations = {rotations}")


def main(args=None):
    rclpy.init(args=args)
    node = GuiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
