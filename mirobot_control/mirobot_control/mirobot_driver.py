#!/usr/bin/env python3

# DO NOT EDIT!!!!!


import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Empty
import serial
import time
import math


class MirobotDriver(Node):
    def __init__(self):
        super().__init__("mirobot_driver")

        try:
            # timeout=0.1 ensures we don't block ROS if hardware is slow
            self.ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.1)
            self.get_logger().info("Connected to Mirobot on /dev/ttyUSB0")
        except Exception as e:
            self.get_logger().error(f"Failed to connect: {e}")
            return

        self.send_gcode("M21 G90")

        # 1. PARAMETER: Speed Control
        # Declare the parameter 'gcode_speed' with a default value of 2000
        self.declare_parameter("gcode_speed", 2000)
        # Add a callback to handle changes dynamically
        self.add_on_set_parameters_callback(self.parameter_callback)
        # Internal variable to store the current speed
        self.feed_rate = self.get_parameter("gcode_speed").value

        # SUBSCRIBER
        self.subscription = self.create_subscription(
            Float64MultiArray, "/mirobot/command_joints", self.command_callback, 10
        )

        # SERVICE
        self.home_srv = self.create_service(
            Empty, "/mirobot/home", self.homing_callback
        )

        # PUBLISHER
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(0.05, self.update_and_publish_joints)

        self.joint_names = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
        self.current_joints = [0.0] * 6
        self.target_joints = [0.0] * 6
        self.last_sent_joints = [0.0] * 6
        self.simulated_speed = 0.05

    def parameter_callback(self, params):
        """Callback to update speed when parameter changes."""
        for param in params:
            if param.name == "gcode_speed":
                if param.type_ == Parameter.Type.INTEGER:
                    self.feed_rate = param.value
                    self.get_logger().info(f"Speed updated to F{self.feed_rate}")
                    return SetParametersResult(successful=True)
        return SetParametersResult(successful=False)

    def send_gcode(self, command):
        command += "\r\n"
        if hasattr(self, "ser"):
            try:
                self.ser.write(command.encode())
            except:
                pass

    def homing_callback(self, request, response):
        self.get_logger().info("Homing...")
        self.send_gcode("$H")
        time.sleep(15.0)
        self.current_joints = [0.0] * 6
        self.target_joints = [0.0] * 6
        self.last_sent_joints = [0.0] * 6
        return response

    def command_callback(self, msg):
        if len(msg.data) != 6:
            return

        self.target_joints = list(msg.data)
        deg = [math.degrees(angle) for angle in msg.data]

        should_send = False
        for i in range(6):
            if abs(deg[i] - self.last_sent_joints[i]) > 0.5:
                should_send = True
                break

        if should_send:
            # USE DYNAMIC FEED RATE
            gcode = f"G1 X{deg[0]:.2f} Y{deg[1]:.2f} Z{deg[2]:.2f} A{deg[3]:.2f} B{deg[4]:.2f} C{deg[5]:.2f} F{self.feed_rate}"
            self.send_gcode(gcode)
            self.last_sent_joints = list(deg)

    def update_and_publish_joints(self):
        tolerance = 0.001
        for i in range(6):
            diff = self.target_joints[i] - self.current_joints[i]
            if abs(diff) > tolerance:
                sign = 1.0 if diff > 0 else -1.0
                step = self.simulated_speed * sign
                if abs(diff) < self.simulated_speed:
                    self.current_joints[i] = self.target_joints[i]
                else:
                    self.current_joints[i] += step

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.current_joints
        self.joint_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MirobotDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
