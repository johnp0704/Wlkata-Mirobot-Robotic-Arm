#!/usr/bin/env python3

# DO NOT EDIT

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import pygame
import ikpy.chain
import numpy as np
import os
import math
import subprocess  # To run 'ros2 param set'
from ament_index_python.packages import get_package_share_directory

# --- CALIBRATED WORKSPACE ---
WINDOW_WIDTH = 800
WINDOW_HEIGHT = 600

# Coordinate Mapping (Meters)
# Top of screen = Closest to Base (X_MIN)
# Bottom of screen = Furthest from Base (X_MAX)
ROBOT_X_MIN = 0.100
ROBOT_X_MAX = 0.350
ROBOT_Y_MIN = -0.220
ROBOT_Y_MAX = 0.220


class MirobotDrawUI(Node):
    def __init__(self):
        super().__init__("mirobot_draw_ui")

        # 1. ROS Setup
        self.pub_path = self.create_publisher(
            Float64MultiArray, "/mirobot/target_path", 10
        )
        self.create_subscription(JointState, "/joint_states", self.joint_callback, 10)

        # 2. Robot Model
        try:
            pkg_share = get_package_share_directory("mirobot_control")
            urdf_file_name = 'mirobot_description.urdf'
            urdf = os.path.join(get_package_share_directory('mirobot_description'), 'urdf', urdf_file_name)
            # Load the chain using ikpy.chain.Chain.from_urdf_file()
            self.chain = ikpy.chain.Chain.from_urdf_file(urdf)
        except Exception as e:
            self.get_logger().warn(f"Could not load URDF: {e}")
            self.chain = None

        self.current_pos = [0.2, 0.0, 0.2]

        # 3. Pygame Setup
        pygame.init()
        self.screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        pygame.display.set_caption("Mirobot Draw Interface")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("Arial", 18)

        # Load Background & Flip
        bg_path = os.path.expanduser(
            "~/ros2_course_ws/src/mirobot_control/resource/Background.png"
        )
        try:
            self.bg_image = pygame.image.load(bg_path)
            # FLIP: Horizontal=True, Vertical=False
            self.bg_image = pygame.transform.flip(self.bg_image, False, False)
            self.bg_image = pygame.transform.scale(
                self.bg_image, (WINDOW_WIDTH, WINDOW_HEIGHT)
            )
            self.get_logger().info(f"Loaded and FLIPPED background from {bg_path}")
        except Exception as e:
            self.get_logger().warn(f"Failed to load background: {e}")
            self.bg_image = None

        # State Variables
        self.screen_points = []
        self.robot_points = []
        self.drawing = False

        # Default Values
        self.z_height_text = "200"
        self.resolution_text = "5"  # Min pixels between points
        self.speed_text = "1"  # Pure pursuit speed multiplier

        # UI Elements (x, y, w, h)
        self.btn_send = pygame.Rect(20, 540, 70, 40)
        self.btn_clear = pygame.Rect(100, 540, 70, 40)

        # Input Boxes
        self.input_z = pygame.Rect(280, 540, 60, 40)
        self.input_res = pygame.Rect(450, 540, 60, 40)
        self.input_speed = pygame.Rect(620, 540, 60, 40)

        self.active_input = None  # Tracks which box is focused

    def screen_to_robot(self, u, v):
        # --- FIXED MAPPING (Inverted Y-axis logic) ---
        # Screen Top (v=0) -> Ratio 0.0 -> ROBOT_X_MIN (Close to Base)
        # Screen Bottom (v=Height) -> Ratio 1.0 -> ROBOT_X_MAX (Far Reach)
        ratio_y = v / WINDOW_HEIGHT
        rob_x = ROBOT_X_MIN + ratio_y * (ROBOT_X_MAX - ROBOT_X_MIN)

        # X-axis (Left/Right) remains the same
        ratio_x = 1.0 - (u / WINDOW_WIDTH)
        rob_y = ROBOT_Y_MIN + ratio_x * (ROBOT_Y_MAX - ROBOT_Y_MIN)

        return rob_x, rob_y

    def robot_to_screen(self, x, y):
        # --- FIXED MAPPING (Inverted Y-axis logic) ---
        # Inverse of above: X_MIN maps to v=0
        norm_x = (x - ROBOT_X_MIN) / (ROBOT_X_MAX - ROBOT_X_MIN)
        v = norm_x * WINDOW_HEIGHT  # Removed the "1.0 - ..."

        norm_y = (y - ROBOT_Y_MIN) / (ROBOT_Y_MAX - ROBOT_Y_MIN)
        u = (1.0 - norm_y) * WINDOW_WIDTH

        return int(u), int(v)

    def dist(self, p1, p2):
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    def joint_callback(self, msg):
        if self.chain is None or len(msg.position) < 6:
            return
        full_joints = [0.0] + list(msg.position[:6])
        if len(full_joints) < len(self.chain.links):
            full_joints += [0.0] * (len(self.chain.links) - len(full_joints))
        matrix = self.chain.forward_kinematics(full_joints)
        self.current_pos = matrix[:3, 3]

    def set_ros_params(self):
        """Sets Z-Height and Speed params."""
        # 1. Set Z Height
        try:
            z_val = float(self.z_height_text)
            subprocess.Popen(
                [
                    "ros2",
                    "param",
                    "set",
                    "/mirobot_pure_pursuit",
                    "z_height",
                    str(z_val),
                ]
            )
        except ValueError:
            pass

        # 2. Set Speed
        try:
            s_val = int(self.speed_text)
            subprocess.Popen(
                ["ros2", "param", "set", "/mirobot_pure_pursuit", "speed", str(s_val)]
            )
        except ValueError:
            pass

    def handle_typing(self, event):
        if self.active_input == "z":
            if event.key == pygame.K_BACKSPACE:
                self.z_height_text = self.z_height_text[:-1]
            else:
                self.z_height_text += event.unicode
        elif self.active_input == "res":
            if event.key == pygame.K_BACKSPACE:
                self.resolution_text = self.resolution_text[:-1]
            else:
                self.resolution_text += event.unicode
        elif self.active_input == "speed":
            if event.key == pygame.K_BACKSPACE:
                self.speed_text = self.speed_text[:-1]
            else:
                self.speed_text += event.unicode

    def draw_input_box(self, rect, text, label, active_id):
        color = (50, 200, 50) if self.active_input == active_id else (50, 50, 50)
        pygame.draw.rect(self.screen, color, rect, 2)

        # Value
        txt_surf = self.font.render(text, True, (0, 0, 0))
        self.screen.blit(txt_surf, (rect.x + 5, rect.y + 10))

        # Label
        lbl_surf = self.font.render(label, True, color)
        self.screen.blit(lbl_surf, (rect.x - 70, rect.y + 10))

    def run(self):
        running = True
        while running and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                # --- MOUSE CLICKS ---
                elif event.type == pygame.MOUSEBUTTONDOWN:
                    mx, my = pygame.mouse.get_pos()

                    if self.btn_send.collidepoint((mx, my)):
                        self.set_ros_params()
                        msg = Float64MultiArray()
                        flat = []
                        for p in self.robot_points:
                            flat.extend([p[0], p[1]])
                        msg.data = flat
                        self.pub_path.publish(msg)
                        self.get_logger().info("Path Sent!")

                    elif self.btn_clear.collidepoint((mx, my)):
                        self.screen_points = []
                        self.robot_points = []

                    # Check Inputs
                    elif self.input_z.collidepoint((mx, my)):
                        self.active_input = "z"
                    elif self.input_res.collidepoint((mx, my)):
                        self.active_input = "res"
                    elif self.input_speed.collidepoint((mx, my)):
                        self.active_input = "speed"

                    else:
                        self.active_input = None
                        self.drawing = True
                        self.screen_points = []
                        self.robot_points = []

                elif event.type == pygame.MOUSEBUTTONUP:
                    self.drawing = False

                # --- TYPING ---
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_RETURN:
                        self.active_input = None
                    else:
                        self.handle_typing(event)

                # --- DRAWING ---
                elif event.type == pygame.MOUSEMOTION and self.drawing:
                    mx, my = pygame.mouse.get_pos()

                    # RESOLUTION FILTER
                    try:
                        res_val = int(self.resolution_text)
                    except:
                        res_val = 5  # Default

                    # Only add point if distance > resolution
                    if (
                        not self.screen_points
                        or self.dist((mx, my), self.screen_points[-1]) > res_val
                    ):
                        self.screen_points.append((mx, my))
                        rx, ry = self.screen_to_robot(mx, my)
                        self.robot_points.append((rx, ry))

            # --- RENDER ---
            if self.bg_image:
                self.screen.blit(self.bg_image, (0, 0))
            else:
                self.screen.fill((30, 30, 30))

            if len(self.screen_points) > 1:
                pygame.draw.lines(
                    self.screen, (255, 255, 0), False, self.screen_points, 3
                )

            rx, ry = self.robot_to_screen(self.current_pos[0], self.current_pos[1])
            pygame.draw.circle(self.screen, (255, 0, 0), (rx, ry), 8)

            # Draw Buttons
            pygame.draw.rect(self.screen, (0, 200, 0), self.btn_send)
            pygame.draw.rect(self.screen, (200, 0, 0), self.btn_clear)
            self.screen.blit(
                self.font.render("SEND", True, (255, 255, 255)),
                (self.btn_send.x + 10, self.btn_send.y + 10),
            )
            self.screen.blit(
                self.font.render("CLEAR", True, (255, 255, 255)),
                (self.btn_clear.x + 5, self.btn_clear.y + 10),
            )

            # Draw Inputs
            self.draw_input_box(self.input_z, self.z_height_text, "Height:", "z")
            self.draw_input_box(self.input_res, self.resolution_text, "Res:", "res")
            self.draw_input_box(self.input_speed, self.speed_text, "Speed:", "speed")

            pygame.display.flip()
            self.clock.tick(30)
        pygame.quit()


def main(args=None):
    rclpy.init(args=args)
    node = MirobotDrawUI()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
