#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class MirobotCartesianSender(Node):
    def __init__(self):
        super().__init__("mirobot_cartesian_sender")

        # TASK 1: CREATE PUBLISHER
        # Publish to topic: "/mirobot/command_cartesian"
        # Message type: Float64MultiArray
        self.cartesian_pub = self.create_publisher(Float64MultiArray, "/mirobot/command_cartesian", 10)

        # TASK 2: DEFINE YOUR SEQUENCE
        # Format: [X(mm), Y(mm), Z(mm), Roll(deg), Pitch(deg), Yaw(deg), DURATION(sec)]
        # Note: The 7th argument is how long the robot waits before the NEXT move.
        self.coord_sequence = [
            # 1. Neutral Center
            [198.6, 0.0, 180.0, 0.0, 0.0, 0.0, 2.0],
            # 2. X-Axis
            [220.0, 0.0, 180.0, 0.0, 0.0, 0.0, 2.0],
            [180.0, 0.0, 180.0, 0.0, 0.0, 0.0, 2.0],
            # 3. Y-Axis
            [198.6, 30.0, 180.0, 0.0, 0.0, 0.0, 2.0],
            [198.6, -30.0, 180.0, 0.0, 0.0, 0.0, 2.0],
            # 4. Z-Axis
            [198.6, 0.0, 210.0, 0.0, 0.0, 0.0, 2.0],
            [198.6, 0.0, 150.0, 0.0, 0.0, 0.0, 2.0],
        ]

        self.index = 0

        # Start the first timer (waits 1.0s before starting the sequence)
        self.timer = self.create_timer(1.0, self.execute_sequence)
        self.get_logger().info("Cartesian Sender Ready.")

    def execute_sequence(self):
        # 1. STOP PREVIOUS TIMER
        # We must cancel the old timer so it doesn't keep firing at the old rate.
        self.timer.cancel()

        # Check if we have reached the end of the list
        if self.index >= len(self.coord_sequence):
            self.get_logger().info("Sequence Complete.")
            return

        # TASK 3: EXTRACT DATA
        # Get the current row from self.coord_sequence
        # Separate it into 'coords' (first 6 items) and 'duration' (7th item)
        current_step = self.coord_sequence[self.index]
        coords = current_step[0:6]
        duration = current_step[6]

        # TASK 4: PUBLISH
        # Create Float64MultiArray, assign coords to .data, and publish

        self.get_logger().info(
            f"Step {self.index}: Target {coords}. Waiting {duration}s"
        )
        self.index += 1

        msg = Float64MultiArray()
        msg.data = coords
        self.cartesian_pub.publish(msg)

        # TASK 5: SET DYNAMIC TIMER
        # Create a NEW timer that waits for 'duration' seconds before calling
        # self.execute_sequence again.
        self.timer = self.create_timer(duration, self.execute_sequence)


def main(args=None):
    rclpy.init(args=args)
    node = MirobotCartesianSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
