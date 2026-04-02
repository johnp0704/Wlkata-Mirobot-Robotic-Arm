#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import math
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import ikpy.chain
import numpy as np
import os
from ament_index_python.packages import get_package_share_directory


class MirobotPurePursuit(Node):
    def __init__(self):
        super().__init__("mirobot_pure_pursuit")

        # 1. PARAMETERS (Z-Height and Speed)
        self.declare_parameter("z_height", 200.0)
        self.declare_parameter("speed", 1)
        self.add_on_set_parameters_callback(self.param_callback)

        self.z_height = self.get_parameter("z_height").value
        self.speed_val = self.get_parameter("speed").value

        # 2. COMMUNICATION (TODO: Complete this section)
        # READ mirobot_draw.py to find the correct Topic Names!

        # TODO: Create a Subscriber for the Path (Float64MultiArray)
        # self.sub_path = ...
        self.sub_path = self.create_subscription(
            Float64MultiArray, "/mirobot/target_path", self.path_callback, 10)

        # TODO: Create a Subscriber for Joint States (JointState)
        # self.sub_joints = ...
        self.sub_joints = self.create_subscription(
            JointState, "/joint_states", self.joint_callback, 10)

        # TODO: Create a Publisher for Cartesian Commands (Float64MultiArray)
        # self.pub_cartesian = ...
        self.pub_cartesian = self.create_publisher(
            Float64MultiArray, "/mirobot/command_cartesian", 10)

        # TODO: Create a Publisher for RViz Markers (Marker)
        # self.pub_marker = ...
        self.pub_marker = self.create_publisher(
            Marker, "/visualization_marker", 10)

        # 3. ROBOT MODEL (IKPy)
        try:
            pkg_share = get_package_share_directory("mirobot_description")
            urdf_file = os.path.join(pkg_share, "urdf", "mirobot_description.urdf")
            self.chain = ikpy.chain.Chain.from_urdf_file(urdf_file)
        except Exception as e:
            self.get_logger().warn(f"Could not load URDF: {e}")
            self.chain = None

        self.current_pos = [0.2, 0.0, 0.2]

        # Path State
        self.path = []
        self.is_active = False
        self.is_approaching = False
        self.last_idx = 0
        self.tick_count = 0

        # Tuning
        self.lookahead = 0.025
        self.max_lag = 0.050

        # Run loop at 20Hz (0.05s)
        self.timer = self.create_timer(0.05, self.control_loop)

    def param_callback(self, params):
        """Updates z_height and speed when changed via GUI."""
        for param in params:
            if param.name == "z_height":
                self.z_height = float(param.value)
                self.get_logger().info(f"Z-Height Updated: {self.z_height}")
            elif param.name == "speed":
                if param.type_ == Parameter.Type.INTEGER:
                    self.speed_val = int(param.value)
                    self.get_logger().info(f"Speed Updated: {self.speed_val}")
        return SetParametersResult(successful=True)

    def joint_callback(self, msg):
        """Updates self.current_pos using Forward Kinematics."""

        # CALCAULATE FORWARD KINEMATICS AND UPDATE self.current_pos
        if self.chain is None or len(msg.position) < 6:
            return
        full_joints = [0.0] + list(msg.position[:6])
        if len(full_joints) < len(self.chain.links):
            full_joints += [0.0] * (len(self.chain.links) - len(full_joints))
        matrix = self.chain.forward_kinematics(full_joints)
        self.current_pos = list(matrix[:3, 3])

    def path_callback(self, msg):
        """Receives the path from the GUI."""
        data = msg.data
        new_path = []
        # Convert flat list [x1, y1, x2, y2...] to [(x1,y1), (x2,y2)...]
        for i in range(0, len(data), 2):
            new_path.append((data[i], data[i + 1]))

        if len(new_path) > 2:
            self.path = new_path
            self.is_active = True

            # Reset State
            self.is_approaching = True
            self.last_idx = 0
            self.tick_count = 0

            self.publish_path_marker()
            self.get_logger().info("Path Received. Approaching Start...")

    def dist(self, p1, p2):
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    def publish_path_marker(self):
        """Publishes the entire path as a YELLOW LINE in RViz."""
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.003
        marker.color.a = 1.0
        marker.color.g = 1.0  # Yellow
        for p in self.path:
            pt = Point()
            pt.x, pt.y, pt.z = p[0], p[1], self.z_height / 1000.0
            marker.points.append(pt)
        self.pub_marker.publish(marker)

    def publish_target_marker(self, target):
        """Publishes the current target as a RED SPHERE in RViz."""
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "target"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = target[0]
        marker.pose.position.y = target[1]
        marker.pose.position.z = self.z_height / 1000.0
        marker.scale.x = 0.015
        marker.scale.y = 0.015
        marker.scale.z = 0.015
        marker.color.a = 1.0
        marker.color.r = 1.0  # Red
        self.pub_marker.publish(marker)

    # helper function to publish target postion in correct units to IK solver - Sarah
    def publish_cartesian(self, target_xy):
        msg = Float64MultiArray()
        msg.data = [
            target_xy[0] * 1000.0,  # X in mm
            target_xy[1] * 1000.0,  # Y in mm
            self.z_height,          # Z in mm
            0.0,                    # Roll
            0.0,                   # Pitch (90.0 would be tool pointing down)
            0.0,                    # Yaw
            ]
        self.pub_cartesian.publish(msg)

    def control_loop(self):
        """Main Pure Pursuit Loop."""
        if not self.is_active or not self.path:
            return

        current_xy = (self.current_pos[0], self.current_pos[1])

        # ==========================================
        # PHASE 1: STRICT APPROACH (WAIT LOGIC)
        # ==========================================
        if self.is_approaching:
            # TODO: Get the start point (index 0)
            start_point = self.path[0]

            # TODO: Publish the target marker and Cartesian Command to move to start point
            self.publish_target_marker(start_point)
            self.publish_cartesian(start_point)

            # TODO: Check Distance
            d = self.dist(current_xy, start_point)
            # If distance < 0.020 (20mm):
            #    Set self.is_approaching = False
            #    Log "Target Reached"
            if d < 0.020: # changed from 0.05 - Sarah
                self.is_approaching = False
                self.get_logger().info("Start point reached. Pure Pursuit begins!")
            # Else:
            #    Print debug info occasionally
            else:
                self.tick_count += 1
                if self.tick_count % 20 == 0:
                    self.get_logger().info(f"Approaching start... dist={d*1000:.1f} mm")

            return  # STOP HERE. Do not run Phase 2 yet.

        # ==========================================
        # PHASE 2: PATH FOLLOWING
        # ==========================================

        # 1. SPEED LOGIC (Skip ticks based on speed_val)
        ticks_to_wait = max(1, 6 - self.speed_val)
        self.tick_count += 1
        if self.tick_count % ticks_to_wait != 0:
            # Keep holding current position
            target = self.path[self.last_idx]
            # Publish command...
            self.publish_target_marker(target)
            self.publish_cartesian(target)
            return

        # 2. FIND CLOSEST POINT (Search Logic)
        # Loop through path starting from self.last_idx to find minimum distance
        search_window = min(self.last_idx + 10, len(self.path))
        closest_idx = self.last_idx
        closest_dist = self.dist(current_xy, self.path[self.last_idx])

        for i in range(self.last_idx, search_window):
            d = self.dist(current_xy, self.path[i])
            if d < closest_dist:
                closest_dist = d
                closest_idx = i      
        # 3. FIND LOOK-AHEAD TARGET
        # Loop forward from closest index until distance > self.lookahead
        target_idx = closest_idx
        for i in range(closest_idx, len(self.path)):
            if self.dist(current_xy, self.path[i]) >= self.lookahead:
                target_idx = i
                break
        else:
            target_idx = len(self.path) - 1
        # 4. UPDATE LAST INDEX (With checks)
        # Ensure we don't jump too far (speed governor)
        # Ensure we don't advance if lagging too much (lag check)
        max_jump = 3
        target_idx = min(target_idx, self.last_idx + max_jump)

        lag = self.dist(current_xy, self.path[self.last_idx])
        if lag < self.max_lag:
            self.last_idx = target_idx
        
        target = self.path[self.last_idx]

        # 5. PUBLISH COMMAND
        # Publish Marker
        # Publish Float64MultiArray to command_cartesian
        self.publish_target_marker(target)
        self.publish_cartesian(target)

        # 6. END CONDITION
        # If at end of list AND close to last point -> Stop
        if self.last_idx >= len(self.path) - 1:
            if self.dist(current_xy, self.path[-1]) < 0.050:
                self.is_active = False
                self.get_logger().info("Path complete!")


def main(args=None):
    rclpy.init(args=args)
    node = MirobotPurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
