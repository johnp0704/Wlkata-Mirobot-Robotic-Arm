#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math
from ament_index_python.packages import get_package_share_directory
import os
import ikpy.chain
from std_msgs.msg import Float64MultiArray
from scipy.optimize import minimize

class MirobotIKSolver(Node):
    def __init__(self):
        super().__init__("mirobot_ik_solver")

        # 1. SUBSCRIBE TO CARTESIAN TARGETS (POSITION + ORIENTATION)
        self.subscription = self.create_subscription(Float64MultiArray, "/mirobot/command_cartesian", self.cartesian_callback, 10)

        # 2. PUBLISH TO ROBOT DRIVER
        self.joint_pub = self.create_publisher(Float64MultiArray, "/mirobot/command_joints", 10)

        # 3. LOAD ROBOT MODEL
        urdf_file_name = 'mirobot_description.urdf'
        urdf = os.path.join(get_package_share_directory('mirobot_description'), 'urdf', urdf_file_name)

        # We have 7 links total (Base + 6 Motors). 
        # We set index 0 (Base) to False, and indices 1-6 (Motors) to True.
        self.chain = ikpy.chain.Chain.from_urdf_file(
            urdf, 
            active_links_mask=[False, True, True, True, True, True, True]
        )

        # 4. DEFINE MOTOR INDICES (Joints 1-6)
        self.motor_indices = [1, 2, 3, 4, 5, 6]

        # 5. EXTRACT JOINT LIMITS (BOUNDS)
        self.joint_limits = []
        for i in self.motor_indices:
            self.joint_limits.append(self.chain.links[i].bounds)

        # Seed: Where the robot starts looking for a solution (Start at "all zeros")
        self.current_full_joints = np.zeros(len(self.chain.links))

        # Give the shoulder and elbow a small "human-like" bend (in radians)
        # This helps prevent singularities on the very first move.
        self.current_full_joints[2] = 0.1  # Joint 2
        self.current_full_joints[3] = 0.2  # Joint 3

        self.get_logger().info("Gradient IK Solver Ready.")

    def get_rotation_matrix(self, r, p, y):
        """Helper to convert Euler angles to a Rotation Matrix."""
        cx, sx = math.cos(r), math.sin(r)
        cy, sy = math.cos(p), math.sin(p)
        cz, sz = math.cos(y), math.sin(y)
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def objective_function(self, active_joints):
        """
        The 'Cost Function' for the optimizer.
        Goal: Return a low number if the robot is close to target, high if far away.
        """
        # TASK 1: MAP OPTIMIZER INPUT TO FULL ROBOT CHAIN
        # 'active_joints' only contains the 6 motor angles.
        # Create a list 'full_joints' that matches len(self.chain.links).
        # Fill the indices specified in self.motor_indices with values from active_joints.

        full_joints = self.current_full_joints.copy() #avoid overwirting the original
        for i, angle in enumerate(active_joints):
            full_joints[self.motor_indices[i]] = angle

        # TASK 2: CALCULATE FORWARD KINEMATICS
        # Use the chain object to find where the robot IS based on these angles.
        # Extract the current Position (XYZ) and Rotation (Matrix).
        transf_mat = self.chain.forward_kinematics(full_joints)

        X = float(transf_mat[0,3])
        Y = float(transf_mat[1,3])
        Z = float(transf_mat[2,3])
        # Use the helper function above to get rotation.
        cur_rotation = transf_mat[0:3, 0:3] #list, [roll, pitch, yaw]

        # TASK 3: CALCULATE ERROR
        # Calculate the distance between the 'current' position and the 'target' position.
        # Calculate the difference between the 'current' rotation and 'target' rotation.
        pos_error = np.linalg.norm(self.target_position - transf_mat[0:3, 3])
        rot_error = np.linalg.norm(self.target_rotation - cur_rotation)

        # TASK 4: RETURN WEIGHTED COST
        # Return the total error. (Hint: Position error is usually weighted higher than rotation).
        return (pos_error * 100.0) + (rot_error * 2.0)

    def cartesian_callback(self, msg):
        if len(msg.data) != 6:
            return

        # 1. PARSE INPUT (Convert mm/deg to m/rad)
        X = msg.data[0] / 1000.0 #convert to meters
        Y = msg.data[1] / 1000.0
        Z = msg.data[2] / 1000.0
        Roll = math.radians(msg.data[3]) #convert to radians
        Pitch = math.radians(msg.data[4])
        Yaw = math.radians(msg.data[5])

        # 2. SET TARGETS
        self.target_position = np.array([X, Y, Z])
        self.target_rotation = self.get_rotation_matrix(Roll, Pitch, Yaw)

        # 3. PREPARE SEED (Start from last known position)
        x0 = [self.current_full_joints[i] for i in self.motor_indices]
        

        # TASK 5: RUN OPTIMIZATION
        # Use scipy.optimize.minimize().
        # You need to pass the objective function, the seed (x0), the method ('L-BFGS-B'), and the bounds.
        result = minimize(self.objective_function, x0, method='L-BFGS-B', bounds=self.joint_limits)

        # TASK 6: PROCESS RESULT
        # If the optimization was successful (result.success):
        #   1. Update self.current_full_joints with the new solution.
        #   2. Publish the result to "/mirobot/command_joints".
        # Else:
        #   Log an error.

        if result.success == True:
            for i, angle in enumerate(result.x):
                self.current_full_joints[self.motor_indices[i]] = angle

            msg = Float64MultiArray()
            msg.data = [float(a) for a in result.x]
            # DEBUG: See what we are sending
            self.get_logger().info(f"IK Success! Publishing angles (rad): {msg.data}")

            self.joint_pub.publish(msg)
        else:
            self.get_logger().info("Error: Check violations on units, reachable space, etc.")


def main(args=None):
    rclpy.init(args=args)
    node = MirobotIKSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()