#!/usr/bin/env python3
"""
Formula-Tron Control GUI

Control panel for F1TENTH car with RealSense camera.

Features:
- Live camera feed (Raw or OpenCV Debug view)
- Manual driving (WASD / Arrow keys)
- Autonomous mode toggle
- Speed limiter
- Emergency stop
"""

import sys
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Joy
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String
from geometry_msgs.msg import Pose, Twist
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
from cv_bridge import CvBridge
import math

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QSlider, QGroupBox, QGridLayout, QScrollArea, QMessageBox
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QImage, QPixmap

import cv2


class RosSignals(QObject):
    image_received = pyqtSignal(np.ndarray)
    debug_image_received = pyqtSignal(np.ndarray)
    status_update = pyqtSignal(str)
    lap_update = pyqtSignal(int, float)  # lap_count, lap_time
    joy_update = pyqtSignal(bool, bool, float, float)  # connected, deadman, speed, steering


class CarControlNode(Node):
    def __init__(self, signals: RosSignals):
        super().__init__('formula_tron_control')
        self.signals = signals
        self.bridge = CvBridge()
        
        # Topics - direct VESC commands
        self.camera_topic = '/camera/color/image_raw'
        self.motor_topic = '/commands/motor/speed'
        self.servo_topic = '/commands/servo/position'
        self.debug_topic = '/vision_debug'
        
        # VESC conversion parameters from vesc.yaml
        self.speed_to_erpm_gain = 4614.0
        self.speed_to_erpm_offset = 0.0
        self.steering_to_servo_gain = -1.2135
        self.steering_to_servo_offset = 0.5304
        
        # State
        self.autonomous_enabled = False  # In autonomous mode (tuning available)
        self.autonomous_running = False   # Actually driving autonomously
        self.current_speed = 0.0
        self.current_steering = 0.0
        self.target_speed = 0.0
        self.target_steering = 0.0
        self.connected = False
        self.debug_connected = False
        self.last_image_time = None
        self.cmd_count = 0
        
        # Smooth ramping parameters
        self.steer_step = 0.05  # How much to change steering per loop (50Hz)
        self.speed_step = 0.1   # How much to change speed per loop
        
        # Joystick state (Logitech F-710)
        self.joy_connected = False
        self.joy_deadman_pressed = False  # LB button (button 4)
        self.joy_speed = 0.0              # Left stick Y (axis 1)
        self.joy_steering = 0.0           # Right stick X (axis 3)
        self.joy_max_speed = 2.0          # Will be synced with GUI slider
        self.joy_last_msg_time = None
        
        # Joystick button mappings (Logitech F-710)
        self.JOY_BTN_LB = 4      # Deadman switch for manual control
        self.JOY_BTN_RB = 5      # Emergency stop / override autonomous
        self.JOY_BTN_A = 0       # (reserved)
        self.JOY_BTN_B = 1       # (reserved)
        self.JOY_AXIS_LEFT_Y = 1   # Speed (forward/back)
        self.JOY_AXIS_RIGHT_X = 3  # Steering (left/right)
        
        # Publishers - direct VESC
        self.motor_pub = self.create_publisher(Float64, self.motor_topic, 10)
        self.servo_pub = self.create_publisher(Float64, self.servo_topic, 10)
        self.auto_enable_pub = self.create_publisher(Bool, '/autonomous_enabled', 10)
        self.auto_start_pub = self.create_publisher(Bool, '/autonomous_start', 10)
        
        # Tuning publishers
        self.pd_pub = self.create_publisher(Float64MultiArray, '/tuning/pd', 10)
        self.hsv_pub = self.create_publisher(Float64MultiArray, '/tuning/hsv', 10)
        self.auto_speed_pub = self.create_publisher(Float64, '/tuning/auto_speed', 10)
        self.track_width_pub = self.create_publisher(Float64, '/tuning/track_width', 10)
        self.steering_bias_pub = self.create_publisher(Float64, '/tuning/steering_bias', 10)
        self.turn_slowdown_pub = self.create_publisher(Float64, '/tuning/turn_slowdown', 10)
        self.smoothing_alpha_pub = self.create_publisher(Float64, '/tuning/smoothing_alpha', 10)
        self.control_mode_pub = self.create_publisher(String, '/tuning/control_mode', 10)
        self.debug_enabled_pub = self.create_publisher(Bool, '/debug_enabled', 10)
        
        # Current tuning values
        self.kp = 0.85
        self.kd = 0.15
        self.hsv_h_min = 35
        self.hsv_h_max = 90
        self.hsv_s_min = 50
        self.hsv_v_min = 50
        self.auto_base_speed = 1.5
        self.steering_bias = 0.0
        self.turn_slowdown = 0.35
        self.smoothing_alpha = 0.55
        
        # Camera subscribers - BEST_EFFORT QoS for GUI responsiveness
        # BEST_EFFORT allows frame drops to prevent GUI freezing
        # Small depth reduces latency (always show latest frame)
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2  # Reduced from 5 for lower latency (always show latest)
        )
        # Debug topic uses BEST_EFFORT so it won't freeze over wifi
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2  # Reduced for lower latency
        )
        self.image_sub = self.create_subscription(Image, self.camera_topic, self.image_callback, camera_qos)
        self.debug_sub = self.create_subscription(Image, self.debug_topic, self.debug_image_callback, debug_qos)
        self.last_debug_time = None
        
        # Lap counter subscribers
        self.lap_count_sub = self.create_subscription(Int32, '/lap_count', self.lap_count_callback, 10)
        self.lap_time_sub = self.create_subscription(Float64, '/lap_time', self.lap_time_callback, 10)
        self.lap_count = 0
        self.last_lap_time = 0.0
        self.best_lap_time = float('inf')
        
        # Joystick subscriber
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        
        # Timers
        self.manual_timer = self.create_timer(0.02, self.publish_manual_drive)
        self.connection_timer = self.create_timer(1.0, self.check_connection)
        
        # Service Client for Reset
        self.reset_client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        
        # Start with zero commands
        self.publish_drive(0.0, 0.0)
        
        self.get_logger().info('Formula-Tron Control Started')
        self.get_logger().info(f'  Camera: {self.camera_topic}')
        self.get_logger().info(f'  Motor:  {self.motor_topic} (DIRECT VESC)')
        self.get_logger().info(f'  Servo:  {self.servo_topic} (DIRECT VESC)')
        self.get_logger().info(f'  Debug:  {self.debug_topic}')
        self.signals.status_update.emit('Waiting for camera...')
    
    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Convert BGR to RGB in ROS thread (non-blocking for GUI)
            rgb_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            self.signals.image_received.emit(rgb_image)
            self.last_image_time = self.get_clock().now()
            if not self.connected:
                self.connected = True
                self.signals.status_update.emit('[OK] Camera connected!')
        except Exception as e:
            self.get_logger().error(f'Image error: {e}')
    
    def debug_image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Convert BGR to RGB in ROS thread (non-blocking for GUI)
            rgb_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            self.signals.debug_image_received.emit(rgb_image)
            self.last_debug_time = self.get_clock().now()
            if not self.debug_connected:
                self.debug_connected = True
                self.get_logger().info('Vision debug stream connected!')
        except Exception as e:
            self.get_logger().error(f'Debug image error: {e}')
    
    def lap_count_callback(self, msg):
        self.lap_count = msg.data
    
    def lap_time_callback(self, msg):
        self.last_lap_time = msg.data
        if msg.data < self.best_lap_time:
            self.best_lap_time = msg.data
        self.signals.lap_update.emit(self.lap_count, self.last_lap_time)
    
    def joy_callback(self, msg):
        """Process joystick input from Logitech F-710 controller."""
        self.joy_last_msg_time = self.get_clock().now()
        
        if not self.joy_connected:
            self.joy_connected = True
            self.get_logger().info('Joystick connected!')
            self.signals.status_update.emit('[OK] Joystick connected!')
        
        # Check button states
        if len(msg.buttons) > self.JOY_BTN_LB:
            self.joy_deadman_pressed = msg.buttons[self.JOY_BTN_LB] == 1
        
        # Check RB button for emergency stop / autonomous override
        if len(msg.buttons) > self.JOY_BTN_RB:
            if msg.buttons[self.JOY_BTN_RB] == 1:
                if self.autonomous_running:
                    # RB pressed during autonomous = emergency stop
                    self.get_logger().warn('Joystick RB pressed - Emergency Stop!')
                    self.emergency_stop()
        
        # Read axis values (only apply if deadman is held)
        if len(msg.axes) > max(self.JOY_AXIS_LEFT_Y, self.JOY_AXIS_RIGHT_X):
            if self.joy_deadman_pressed:
                # Left stick Y-axis for speed (forward positive, back negative)
                raw_speed = msg.axes[self.JOY_AXIS_LEFT_Y]
                self.joy_speed = raw_speed * self.joy_max_speed
                
                # Right stick X-axis for steering (left positive, right negative)
                raw_steer = msg.axes[self.JOY_AXIS_RIGHT_X]
                self.joy_steering = raw_steer * 0.45  # Max steering angle
                
            # Manual control handled in GUI timer to avoid keyboard/joystick conflict
            else:
                # Deadman not pressed - clear joystick inputs
                self.joy_speed = 0.0
                self.joy_steering = 0.0
        
        # Emit signal for GUI update
        self.signals.joy_update.emit(
            self.joy_connected,
            self.joy_deadman_pressed,
            self.joy_speed,
            self.joy_steering
        )
    
    def check_connection(self):
        now = self.get_clock().now()
        
        # Camera connection watchdog
        if self.last_image_time:
            elapsed = (now - self.last_image_time).nanoseconds / 1e9
            if elapsed > 2.0:
                if self.connected:
                    self.connected = False
                    self.get_logger().warn(f'Camera connection lost! No frame for {elapsed:.1f}s')
                    self.signals.status_update.emit('[!] Camera connection lost!')
        
        # Debug stream watchdog - warn if debug view is selected but no data
        if self.last_debug_time:
            debug_elapsed = (now - self.last_debug_time).nanoseconds / 1e9
            if debug_elapsed > 2.0 and self.debug_connected:
                self.debug_connected = False
                self.get_logger().warn('Vision debug stream lost!')
        
        # Joystick connection watchdog
        if self.joy_last_msg_time:
            joy_elapsed = (now - self.joy_last_msg_time).nanoseconds / 1e9
            if joy_elapsed > 1.0 and self.joy_connected:
                self.joy_connected = False
                self.joy_deadman_pressed = False
                self.joy_speed = 0.0
                self.joy_steering = 0.0
                self.get_logger().warn('Joystick connection lost!')
                self.signals.status_update.emit('[!] Joystick connection lost!')
                self.signals.joy_update.emit(False, False, 0.0, 0.0)
    
    def reset_robot_pose(self):
        """Reset robot to start line."""
        if not self.reset_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Reset service not available')
            return

        req = SetEntityState.Request()
        state = EntityState()
        state.name = 'f1tenth'  # Name of the robot model in Gazebo
        state.pose = Pose()
        state.pose.position.x = 0.0
        state.pose.position.y = -1.8  # Center of bottom straight (on the line)
        state.pose.position.z = 0.1
        state.pose.orientation.x = 0.0
        state.pose.orientation.y = 0.0
        state.pose.orientation.z = 0.0
        state.pose.orientation.w = 1.0
        state.twist = Twist() # Zero velocity
        
        req.state = state
        
        # Call async (don't block)
        future = self.reset_client.call_async(req)
        # We don't wait for result to avoid freezing GUI

    def set_autonomous(self, enabled):
        self.autonomous_enabled = enabled
        
        # Send stop command when switching modes
        self.target_speed = 0.0
        self.target_steering = 0.0
        self.publish_drive(0.0, 0.0)
        
        msg = Bool()
        msg.data = enabled
        self.auto_enable_pub.publish(msg)
        
        if not enabled:
            # Exiting autonomous mode also stops driving
            self.autonomous_running = False
            self.set_autonomous_start(False)
    
    def set_autonomous_start(self, running):
        self.autonomous_running = running
        msg = Bool()
        msg.data = running
        self.auto_start_pub.publish(msg)
    
    def set_manual_control(self, speed, steering):
        self.target_speed = speed
        self.target_steering = steering
    
    def publish_manual_drive(self):
        if not self.autonomous_enabled:  # Only in manual mode
            # Smooth steering
            diff = self.target_steering - self.current_steering
            if abs(diff) < self.steer_step:
                self.current_steering = self.target_steering
            else:
                self.current_steering += self.steer_step * (1.0 if diff > 0 else -1.0)
                
            # Smooth speed changes
            diff_spd = self.target_speed - self.current_speed
            if abs(diff_spd) < self.speed_step:
                self.current_speed = self.target_speed
            else:
                self.current_speed += self.speed_step * (1.0 if diff_spd > 0 else -1.0)
                
            self.publish_drive(self.current_speed, self.current_steering)
    
    def publish_drive(self, speed, steering):
        # Convert speed (m/s) to ERPM
        erpm = self.speed_to_erpm_gain * speed + self.speed_to_erpm_offset
        motor_msg = Float64()
        motor_msg.data = float(erpm)
        
        # Convert steering (radians) to servo position (0.0 - 1.0)
        servo_pos = self.steering_to_servo_gain * steering + self.steering_to_servo_offset
        servo_pos = max(0.15, min(0.85, servo_pos))  # SAFE LIMITS
        servo_msg = Float64()
        servo_msg.data = float(servo_pos)
        
        # Publish to VESC
        self.motor_pub.publish(motor_msg)
        self.servo_pub.publish(servo_msg)
        
        self.current_speed = speed
        self.current_steering = steering
        self.cmd_count += 1
    
    def emergency_stop(self):
        # Stop the car immediately
        self.autonomous_enabled = False
        self.autonomous_running = False
        self.target_speed = 0.0
        self.target_steering = 0.0
        self.current_speed = 0.0
        self.current_steering = 0.0
        
        # Send multiple stop commands
        for _ in range(5):
            self.publish_drive(0.0, 0.0)
        
        # Publish state changes to vision controller
        msg = Bool()
        msg.data = False
        self.auto_enable_pub.publish(msg)
        self.auto_start_pub.publish(msg)
        
        self.get_logger().warn('EMERGENCY STOP!')
    
    def publish_pd(self, kp, kd):
        self.kp = kp
        self.kd = kd
        msg = Float64MultiArray()
        msg.data = [float(kp), float(kd)]
        self.pd_pub.publish(msg)
    
    def publish_hsv(self, h_min, h_max, s_min, v_min):
        self.hsv_h_min = h_min
        self.hsv_h_max = h_max
        self.hsv_s_min = s_min
        self.hsv_v_min = v_min
        msg = Float64MultiArray()
        msg.data = [float(h_min), float(h_max), float(s_min), float(v_min)]
        self.hsv_pub.publish(msg)
    
    def publish_auto_speed(self, speed):
        self.auto_base_speed = speed
        msg = Float64()
        msg.data = float(speed)
        self.auto_speed_pub.publish(msg)

    def publish_track_width(self, width):
        msg = Float64()
        msg.data = float(width)
        self.track_width_pub.publish(msg)

    def publish_steering_bias(self, bias):
        self.steering_bias = bias
        msg = Float64()
        msg.data = float(bias)
        self.steering_bias_pub.publish(msg)
    
    def publish_turn_slowdown(self, slowdown):
        self.turn_slowdown = slowdown
        msg = Float64()
        msg.data = float(slowdown)
        self.turn_slowdown_pub.publish(msg)
    
    def publish_smoothing_alpha(self, alpha):
        self.smoothing_alpha = alpha
        msg = Float64()
        msg.data = float(alpha)
        self.smoothing_alpha_pub.publish(msg)
    
    def publish_control_mode(self, mode):
        msg = String()
        msg.data = mode
        self.control_mode_pub.publish(msg)


class ControlGUI(QMainWindow):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.setWindowTitle('Formula-Tron Control')
        self.setMinimumSize(950, 600)
        
        self.keys_pressed = set()
        self.max_speed = 2.0
        self.max_reverse_speed = 1.0  # Dedicated reverse speed limit
        self.show_debug_view = False
        self.last_raw_image = None
        self.last_debug_image = None
        
        self.setup_style()
        self.setup_ui()
        
        self.ros_node.signals.image_received.connect(self.on_raw_image)
        self.ros_node.signals.debug_image_received.connect(self.on_debug_image)
        self.ros_node.signals.status_update.connect(self.update_status)
        self.ros_node.signals.lap_update.connect(self.update_lap)
        self.ros_node.signals.joy_update.connect(self.update_joystick)
        
        # UI update timer - 50ms = 20Hz (sufficient for smooth display)
        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.update_ui)
        self.ui_timer.start(50)  # 20Hz update rate
        
        # Key processing timer - 20ms = 50Hz (matches control loop rate)
        self.key_timer = QTimer()
        self.key_timer.timeout.connect(self.process_keys)
        self.key_timer.start(20)  # 50Hz for responsive control
        
        self.setFocusPolicy(Qt.StrongFocus)
    
    def setup_style(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #1a1a1a; }
            QLabel { color: #eaeaea; font-size: 13px; }
            QGroupBox {
                color: #ff4444; font-size: 13px; font-weight: bold;
                border: 2px solid #ff4444; border-radius: 6px;
                margin-top: 6px; padding-top: 6px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QPushButton {
                background-color: #2a2a2a; color: #eaeaea;
                border: 2px solid #444; border-radius: 6px;
                padding: 8px 12px; font-size: 13px; font-weight: bold;
            }
            QPushButton:hover { background-color: #3a3a3a; border-color: #ff4444; }
            QPushButton:pressed { background-color: #ff4444; color: #000; }
            QSlider::groove:horizontal {
                border: 1px solid #444; height: 10px;
                background: #2a2a2a; border-radius: 5px;
            }
            QSlider::handle:horizontal {
                background: #ff4444; border: 2px solid #ff4444;
                width: 20px; margin: -6px 0; border-radius: 10px;
            }
        """)
    
    def setup_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        main = QHBoxLayout(central)
        main.setSpacing(10)
        main.setContentsMargins(10, 10, 10, 10)
        
        # Helper function to create clickable info icon
        def info_icon(info_text, title="Info"):
            btn = QPushButton('?')
            btn.setFixedSize(20, 20)
            btn.setStyleSheet("""
                QPushButton {
                    background: transparent;
                    border: none;
                    color: #4a9eff;
                    font-size: 16px;
                    font-weight: bold;
                    padding: 0;
                }
                QPushButton:hover {
                    color: #6bb6ff;
                }
            """)
            btn.setCursor(Qt.WhatsThisCursor)
            
            def show_info():
                msg = QMessageBox()
                msg.setWindowTitle(title)
                msg.setText(info_text)
                msg.setIcon(QMessageBox.Information)
                # Light theme styling
                msg.setStyleSheet("""
                    QMessageBox {
                        background-color: #ffffff;
                    }
                    QLabel {
                        color: #000000;
                        font-size: 13px;
                    }
                    QPushButton {
                        background-color: #e0e0e0;
                        color: #000000;
                        border: 1px solid #999;
                        border-radius: 3px;
                        padding: 5px 15px;
                        font-size: 12px;
                    }
                    QPushButton:hover {
                        background-color: #d0d0d0;
                    }
                """)
                msg.exec_()
            
            btn.clicked.connect(show_info)
            return btn
        
        # Left - Camera
        left = QVBoxLayout()
        cam_group = QGroupBox('Vision Pipeline')
        cam_layout = QVBoxLayout(cam_group)
        cam_layout.setContentsMargins(5, 15, 5, 5)
        
        # View toggle button
        view_row = QHBoxLayout()
        self.view_toggle_btn = QPushButton('Current view: RAW Camera (click to switch)')
        self.view_toggle_btn.setCheckable(True)
        self.view_toggle_btn.setChecked(False) # Default to raw camera
        self.view_toggle_btn.setStyleSheet("QPushButton { padding: 6px; } QPushButton:checked { background-color: #0066cc; border-color: #0088ff; }")
        self.view_toggle_btn.clicked.connect(self.on_view_toggle)
        view_row.addWidget(self.view_toggle_btn)
        cam_layout.addLayout(view_row)
        
        self.camera_label = QLabel('Waiting for camera...')
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(320, 240)
        self.camera_label.setScaledContents(True)
        self.camera_label.setStyleSheet("background-color: #000; border: 3px solid #ff4444; border-radius: 8px; color: #666;")
        cam_layout.addWidget(self.camera_label)
        left.addWidget(cam_group)
        
        self.status_label = QLabel('Status: Starting...')
        self.status_label.setStyleSheet("background-color: #2a2a2a; padding: 12px; border-radius: 6px; color: #ff4444; font-weight: bold;")
        left.addWidget(self.status_label)
        
        # Debug info
        self.debug_label = QLabel('CMD Count: 0 | Mode: DIRECT VESC')
        self.debug_label.setStyleSheet("color: #888; font-size: 11px;")
        left.addWidget(self.debug_label)
        
        # Lap Counter (moved to bottom left)
        lap_group = QGroupBox('Lap Counter')
        lap_layout = QVBoxLayout(lap_group)
        self.lap_count_lbl = QLabel('Lap: 0')
        self.lap_count_lbl.setAlignment(Qt.AlignCenter)
        self.lap_count_lbl.setStyleSheet('font-size: 24px; font-weight: bold; color: #00ff00;')
        lap_layout.addWidget(self.lap_count_lbl)
        
        self.lap_time_lbl = QLabel('Last: --  Best: --')
        self.lap_time_lbl.setAlignment(Qt.AlignCenter)
        self.lap_time_lbl.setStyleSheet('font-size: 14px;')
        lap_layout.addWidget(self.lap_time_lbl)
        left.addWidget(lap_group)
        
        # Speed/Steering Status (moved to bottom left)
        status_group = QGroupBox('Current Status')
        status_layout = QVBoxLayout(status_group)
        self.speed_lbl = QLabel('Speed: 0.00 m/s')
        self.steer_lbl = QLabel('Steering: 0.00 rad')
        self.speed_lbl.setAlignment(Qt.AlignCenter)
        self.steer_lbl.setAlignment(Qt.AlignCenter)
        self.speed_lbl.setStyleSheet('font-size: 16px; font-weight: bold;')
        self.steer_lbl.setStyleSheet('font-size: 16px; font-weight: bold;')
        status_layout.addWidget(self.speed_lbl)
        status_layout.addWidget(self.steer_lbl)
        left.addWidget(status_group)
        
        main.addLayout(left, stretch=2)
        
        # Right - Controls
        right = QVBoxLayout()
        
        # Emergency Stop
        self.stop_btn = QPushButton('EMERGENCY STOP\n[SPACE]')
        self.stop_btn.setStyleSheet("QPushButton { background-color: #cc0000; color: white; font-size: 18px; padding: 20px; border: 3px solid #ff0000; } QPushButton:hover { background-color: #ff0000; }")
        self.stop_btn.clicked.connect(self.emergency_stop)
        right.addWidget(self.stop_btn)
        
        # Reset Button
        self.reset_robot_btn = QPushButton('RESET CAR POSITION')
        self.reset_robot_btn.setStyleSheet("QPushButton { background-color: #444444; color: white; font-size: 14px; padding: 10px; border: 2px solid #666; } QPushButton:hover { background-color: #666666; }")
        self.reset_robot_btn.clicked.connect(self.reset_robot)
        right.addWidget(self.reset_robot_btn)
        
        # Autonomous
        auto_group = QGroupBox('Autonomous')
        auto_layout = QVBoxLayout(auto_group)
        
        # Mode toggle button
        self.auto_btn = QPushButton('ENTER AUTONOMOUS MODE')
        self.auto_btn.setCheckable(True)
        self.auto_btn.setStyleSheet("QPushButton { font-size: 14px; padding: 12px; } QPushButton:checked { background-color: #0066cc; border-color: #0088ff; }")
        self.auto_btn.clicked.connect(self.on_auto_toggle)
        auto_layout.addWidget(self.auto_btn)
        
        # Start/Pause button (only visible in autonomous mode)
        self.auto_start_btn = QPushButton('> START DRIVING')
        self.auto_start_btn.setCheckable(True)
        self.auto_start_btn.setStyleSheet("QPushButton { font-size: 16px; padding: 15px; font-weight: bold; } QPushButton:checked { background-color: #00aa00; border-color: #00ff00; }")
        self.auto_start_btn.clicked.connect(self.on_auto_start_toggle)
        self.auto_start_btn.setVisible(False)  # Hidden until autonomous mode enabled
        auto_layout.addWidget(self.auto_start_btn)
        
        self.auto_status = QLabel('Enter AUTO mode to tune parameters')
        self.auto_status.setStyleSheet("color: #888; font-size: 11px;")
        self.auto_status.setAlignment(Qt.AlignCenter)
        auto_layout.addWidget(self.auto_status)
        right.addWidget(auto_group)
        
        # Manual Control
        manual_group = QGroupBox('Manual (WASD + Joystick)')
        manual_layout = QVBoxLayout(manual_group)
        grid = QGridLayout()
        
        self.btn_w = QPushButton('W\nFWD')
        self.btn_s = QPushButton('S\nBACK')
        self.btn_a = QPushButton('A\nLEFT')
        self.btn_d = QPushButton('D\nRIGHT')
        for b in [self.btn_w, self.btn_s, self.btn_a, self.btn_d]:
            b.setMinimumSize(80, 70)
        
        grid.addWidget(self.btn_w, 0, 1)
        grid.addWidget(self.btn_a, 1, 0)
        grid.addWidget(self.btn_d, 1, 2)
        grid.addWidget(self.btn_s, 2, 1)
        
        self.btn_w.pressed.connect(lambda: self.keys_pressed.add(Qt.Key_W))
        self.btn_w.released.connect(lambda: self.keys_pressed.discard(Qt.Key_W))
        self.btn_s.pressed.connect(lambda: self.keys_pressed.add(Qt.Key_S))
        self.btn_s.released.connect(lambda: self.keys_pressed.discard(Qt.Key_S))
        self.btn_a.pressed.connect(lambda: self.keys_pressed.add(Qt.Key_A))
        self.btn_a.released.connect(lambda: self.keys_pressed.discard(Qt.Key_A))
        self.btn_d.pressed.connect(lambda: self.keys_pressed.add(Qt.Key_D))
        self.btn_d.released.connect(lambda: self.keys_pressed.discard(Qt.Key_D))
        
        manual_layout.addLayout(grid)
        
        # Joystick status
        self.joy_status_lbl = QLabel('Joystick: Not connected')
        self.joy_status_lbl.setAlignment(Qt.AlignCenter)
        self.joy_status_lbl.setStyleSheet('color: #888; font-size: 12px; margin-top: 8px;')
        manual_layout.addWidget(self.joy_status_lbl)
        right.addWidget(manual_group)
        
        # Speed Limit
        speed_group = QGroupBox()
        speed_layout = QVBoxLayout(speed_group)
        speed_header = QHBoxLayout()
        speed_title = QLabel('Speed Limit')
        speed_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        speed_header.addWidget(speed_title)
        speed_header.addWidget(info_icon('Maximum speed for manual control (m/s).\n\nLimits both forward movement and steering response.', 'Speed Limit'))
        speed_header.addStretch()
        speed_layout.addLayout(speed_header)
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setMinimum(5)
        self.speed_slider.setMaximum(50)
        self.speed_slider.setValue(20)
        self.speed_slider.valueChanged.connect(self.on_speed_change)
        self.speed_limit_lbl = QLabel('Max: 2.0 m/s (SAFE)')
        self.speed_limit_lbl.setAlignment(Qt.AlignCenter)
        self.speed_limit_lbl.setStyleSheet('font-size: 18px; font-weight: bold; color: #00aa00;')
        speed_layout.addWidget(self.speed_slider)
        speed_layout.addWidget(self.speed_limit_lbl)
        right.addWidget(speed_group)
        
        # Reverse Speed Limit
        reverse_group = QGroupBox()
        reverse_layout = QVBoxLayout(reverse_group)
        reverse_header = QHBoxLayout()
        reverse_title = QLabel('Reverse Speed')
        reverse_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        reverse_header.addWidget(reverse_title)
        reverse_header.addWidget(info_icon('Maximum reverse/backward speed (m/s).\n\n⚠️ Set above 0.3 m/s to avoid motor cogging.', 'Reverse Speed'))
        reverse_header.addStretch()
        reverse_layout.addLayout(reverse_header)
        self.reverse_slider = QSlider(Qt.Horizontal)
        self.reverse_slider.setMinimum(30)   # 0.30 m/s minimum
        self.reverse_slider.setMaximum(200)  # 2.0 m/s (safe max)
        self.reverse_slider.setValue(100)    # Default 1.0 m/s
        self.reverse_slider.valueChanged.connect(self.on_reverse_change)
        self.reverse_limit_lbl = QLabel('Max Reverse: 1.0 m/s')
        self.reverse_limit_lbl.setAlignment(Qt.AlignCenter)
        self.reverse_limit_lbl.setStyleSheet('font-size: 16px; font-weight: bold; color: #ffaa00;')
        reverse_layout.addWidget(self.reverse_slider)
        reverse_layout.addWidget(self.reverse_limit_lbl)
        right.addWidget(reverse_group)
        
        right.addStretch()
        
        help_lbl = QLabel('WASD=Drive  SPACE=Stop  |  Joystick: LB+Sticks')
        help_lbl.setStyleSheet('color: #888; font-size: 11px;')
        right.addWidget(help_lbl)
        
        main.addLayout(right, stretch=1)
        
        # Third column - Tuning
        tuning_scroll = QScrollArea()
        tuning_scroll.setWidgetResizable(True)
        tuning_scroll.setFrameShape(0) # No border
        tuning_scroll.setStyleSheet("""
            QScrollArea { background: transparent; }
            QScrollBar:vertical {
                background: #2a2a2a;
                width: 8px;
                border-radius: 4px;
            }
            QScrollBar::handle:vertical {
                background: #555;
                border-radius: 4px;
            }
        """)
        
        tuning_container = QWidget()
        tuning_container.setStyleSheet("background: transparent;")
        tuning = QVBoxLayout(tuning_container)
        tuning.setContentsMargins(0, 0, 5, 0) # Right margin for scrollbar
        
        # Control Mode Switch - Removed (only SIMPLE mode supported)

        # PD Tuning
        pd_group = QGroupBox('PD Tuning')
        pd_layout = QVBoxLayout(pd_group)
        
        # Kp slider
        kp_row = QHBoxLayout()
        kp_row.addWidget(QLabel('Kp:'))
        kp_row.addWidget(info_icon('Proportional gain: Higher = more aggressive steering correction\nToo high = oscillation, Too low = sluggish response'))
        self.kp_slider = QSlider(Qt.Horizontal)
        self.kp_slider.setMinimum(10)
        self.kp_slider.setMaximum(300)
        self.kp_slider.setValue(85)
        self.kp_slider.valueChanged.connect(self.on_pd_change)
        kp_row.addWidget(self.kp_slider)
        self.kp_lbl = QLabel('0.85')
        self.kp_lbl.setMinimumWidth(40)
        kp_row.addWidget(self.kp_lbl)
        pd_layout.addLayout(kp_row)
        
        # Kd slider
        kd_row = QHBoxLayout()
        kd_row.addWidget(QLabel('Kd:'))
        kd_row.addWidget(info_icon('Derivative gain: Dampens oscillations and smooths steering\nHigher = less wobble, Too high = sluggish turns'))
        self.kd_slider = QSlider(Qt.Horizontal)
        self.kd_slider.setMinimum(0)
        self.kd_slider.setMaximum(100)
        self.kd_slider.setValue(20)  # Updated to match config.py default (0.20)
        self.kd_slider.valueChanged.connect(self.on_pd_change)
        kd_row.addWidget(self.kd_slider)
        self.kd_lbl = QLabel('0.20')
        self.kd_lbl.setMinimumWidth(40)
        kd_row.addWidget(self.kd_lbl)
        pd_layout.addLayout(kd_row)
        
        tuning.addWidget(pd_group)
        
        # Auto Speed
        auto_spd_group = QGroupBox()
        auto_spd_layout = QVBoxLayout(auto_spd_group)
        auto_spd_header = QHBoxLayout()
        auto_spd_title = QLabel('Auto Speed')
        auto_spd_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        auto_spd_header.addWidget(auto_spd_title)
        auto_spd_header.addWidget(info_icon('Base speed during autonomous driving (m/s)\n\nSpeed reduces automatically in tight turns.', 'Auto Speed'))
        auto_spd_header.addStretch()
        auto_spd_layout.addLayout(auto_spd_header)
        self.auto_speed_slider = QSlider(Qt.Horizontal)
        self.auto_speed_slider.setMinimum(5)
        self.auto_speed_slider.setMaximum(40)
        self.auto_speed_slider.setValue(15)
        self.auto_speed_slider.valueChanged.connect(self.on_auto_speed_change)
        self.auto_speed_lbl = QLabel('1.5 m/s')
        self.auto_speed_lbl.setAlignment(Qt.AlignCenter)
        self.auto_speed_lbl.setStyleSheet('font-weight: bold;')
        auto_spd_layout.addWidget(self.auto_speed_slider)
        auto_spd_layout.addWidget(self.auto_speed_lbl)
        tuning.addWidget(auto_spd_group)
        
        # Track Width Tuning
        self.width_group = QGroupBox()
        width_layout = QVBoxLayout(self.width_group)
        width_header = QHBoxLayout()
        width_title = QLabel('Track Width (px)')
        width_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        width_header.addWidget(width_title)
        width_header.addWidget(info_icon('Expected pixel distance between left and right lane lines.\n\nUsed for one-sided tracking fallback (SIMPLE mode only).', 'Track Width'))
        width_header.addStretch()
        width_layout.addLayout(width_header)
        self.width_slider = QSlider(Qt.Horizontal)
        self.width_slider.setMinimum(200)
        self.width_slider.setMaximum(800)
        self.width_slider.setValue(550)
        self.width_slider.valueChanged.connect(self.on_width_change)
        
        self.width_lbl = QLabel('550 px')
        self.width_lbl.setAlignment(Qt.AlignCenter)
        self.width_lbl.setStyleSheet('font-weight: bold;')
        
        width_layout.addWidget(self.width_slider)
        width_layout.addWidget(self.width_lbl)
        tuning.addWidget(self.width_group)
        
        # Steering Bias (fixes camera misalignment)
        bias_group = QGroupBox()
        bias_layout = QVBoxLayout(bias_group)
        bias_header = QHBoxLayout()
        bias_title = QLabel('Steering Bias')
        bias_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        bias_header.addWidget(bias_title)
        bias_header.addWidget(info_icon('Steering offset to correct for camera misalignment.\n\nNegative = pull LEFT\nPositive = pull RIGHT', 'Steering Bias'))
        bias_header.addStretch()
        bias_layout.addLayout(bias_header)
        self.bias_slider = QSlider(Qt.Horizontal)
        self.bias_slider.setMinimum(-20)  # -0.20 radians
        self.bias_slider.setMaximum(20)   # +0.20 radians
        self.bias_slider.setValue(0)
        self.bias_slider.valueChanged.connect(self.on_bias_change)
        
        self.bias_lbl = QLabel('0.00 (center)')
        self.bias_lbl.setAlignment(Qt.AlignCenter)
        self.bias_lbl.setStyleSheet('font-weight: bold;')
        
        bias_layout.addWidget(self.bias_slider)
        bias_layout.addWidget(self.bias_lbl)
        tuning.addWidget(bias_group)
        
        # Turn Slowdown (how much to slow down in turns)
        slowdown_group = QGroupBox()
        slowdown_layout = QVBoxLayout(slowdown_group)
        slowdown_header = QHBoxLayout()
        slowdown_title = QLabel('Turn Slowdown')
        slowdown_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        slowdown_header.addWidget(slowdown_title)
        slowdown_header.addWidget(info_icon('How much to slow down in turns:\n\n• 0% = Full speed through corners\n• 50% = Normal braking\n• 100% = Almost stop in turns', 'Turn Slowdown'))
        slowdown_header.addStretch()
        slowdown_layout.addLayout(slowdown_header)
        self.slowdown_slider = QSlider(Qt.Horizontal)
        self.slowdown_slider.setMinimum(0)   # 0 = no slowdown (full speed through turns)
        self.slowdown_slider.setMaximum(100) # 100 = 1.0 = full stop in turns
        self.slowdown_slider.setValue(35)    # Default 0.35
        self.slowdown_slider.valueChanged.connect(self.on_slowdown_change)
        
        self.slowdown_lbl = QLabel('35% (Aggressive)')
        self.slowdown_lbl.setAlignment(Qt.AlignCenter)
        self.slowdown_lbl.setStyleSheet('font-weight: bold; color: #ffaa00;')
        
        slowdown_layout.addWidget(self.slowdown_slider)
        slowdown_layout.addWidget(self.slowdown_lbl)
        tuning.addWidget(slowdown_group)

        # Smoothing Alpha (how much to smooth target position)
        smoothing_group = QGroupBox()
        smoothing_layout = QVBoxLayout(smoothing_group)
        smoothing_header = QHBoxLayout()
        smoothing_title = QLabel('Target Smoothing')
        smoothing_title.setStyleSheet('font-weight: bold; color: #ff5555; font-size: 13px;')
        smoothing_header.addWidget(smoothing_title)
        smoothing_header.addWidget(info_icon('How much to smooth target position:\n\n• Lower = Smoother but slower response\n• Higher = More responsive but can be jittery', 'Target Smoothing'))
        smoothing_header.addStretch()
        smoothing_layout.addLayout(smoothing_header)
        self.smoothing_slider = QSlider(Qt.Horizontal)
        self.smoothing_slider.setMinimum(30)   # 0.30 = very smooth, slow response
        self.smoothing_slider.setMaximum(90)  # 0.90 = very responsive, less smooth
        self.smoothing_slider.setValue(55)     # Default 0.55
        self.smoothing_slider.valueChanged.connect(self.on_smoothing_change)
        
        self.smoothing_lbl = QLabel('0.55 (Balanced)')
        self.smoothing_lbl.setAlignment(Qt.AlignCenter)
        self.smoothing_lbl.setStyleSheet('font-weight: bold; color: #00aa00;')
        
        smoothing_layout.addWidget(self.smoothing_slider)
        smoothing_layout.addWidget(self.smoothing_lbl)
        tuning.addWidget(smoothing_group)

        # HSV Tuning - Hidden (uncomment to enable)
        # hsv_group = QGroupBox('HSV Color (Green)')
        # hsv_layout = QVBoxLayout(hsv_group)
        # 
        # # H min
        # h_min_row = QHBoxLayout()
        # h_min_row.addWidget(QLabel('H min:'))
        # self.h_min_slider = QSlider(Qt.Horizontal)
        # self.h_min_slider.setMinimum(0)
        # self.h_min_slider.setMaximum(90)
        # self.h_min_slider.setValue(35)
        # self.h_min_slider.valueChanged.connect(self.on_hsv_change)
        # self.h_min_slider.setToolTip('Hue minimum: Lower bound of green color range (0-180)\nGreen is typically 35-90')
        # h_min_row.addWidget(self.h_min_slider)
        # self.h_min_lbl = QLabel('35')
        # self.h_min_lbl.setMinimumWidth(30)
        # h_min_row.addWidget(self.h_min_lbl)
        # hsv_layout.addLayout(h_min_row)
        # 
        # # H max
        # h_max_row = QHBoxLayout()
        # h_max_row.addWidget(QLabel('H max:'))
        # self.h_max_slider = QSlider(Qt.Horizontal)
        # self.h_max_slider.setMinimum(60)
        # self.h_max_slider.setMaximum(180)
        # self.h_max_slider.setValue(90)
        # self.h_max_slider.valueChanged.connect(self.on_hsv_change)
        # self.h_max_slider.setToolTip('Hue maximum: Upper bound of green color range (0-180)\nGreen is typically 35-90')
        # h_max_row.addWidget(self.h_max_slider)
        # self.h_max_lbl = QLabel('90')
        # self.h_max_lbl.setMinimumWidth(30)
        # h_max_row.addWidget(self.h_max_lbl)
        # hsv_layout.addLayout(h_max_row)
        # 
        # # S min
        # s_min_row = QHBoxLayout()
        # s_min_row.addWidget(QLabel('S min:'))
        # self.s_min_slider = QSlider(Qt.Horizontal)
        # self.s_min_slider.setMinimum(0)
        # self.s_min_slider.setMaximum(255)
        # self.s_min_slider.setValue(50)
        # self.s_min_slider.valueChanged.connect(self.on_hsv_change)
        # self.s_min_slider.setToolTip('Saturation minimum: How "colorful" the green must be (0-255)\nHigher = ignores pale/washed out colors')
        # s_min_row.addWidget(self.s_min_slider)
        # self.s_min_lbl = QLabel('50')
        # self.s_min_lbl.setMinimumWidth(30)
        # s_min_row.addWidget(self.s_min_lbl)
        # hsv_layout.addLayout(s_min_row)
        # 
        # # V min
        # v_min_row = QHBoxLayout()
        # v_min_row.addWidget(QLabel('V min:'))
        # self.v_min_slider = QSlider(Qt.Horizontal)
        # self.v_min_slider.setMinimum(0)
        # self.v_min_slider.setMaximum(255)
        # self.v_min_slider.setValue(50)
        # self.v_min_slider.valueChanged.connect(self.on_hsv_change)
        # self.v_min_slider.setToolTip('Value/Brightness minimum: How bright the green must be (0-255)\nHigher = ignores dark/shadowed areas')
        # v_min_row.addWidget(self.v_min_slider)
        # self.v_min_lbl = QLabel('50')
        # self.v_min_lbl.setMinimumWidth(30)
        # v_min_row.addWidget(self.v_min_lbl)
        # hsv_layout.addLayout(v_min_row)
        # 
        # tuning.addWidget(hsv_group)
        
        # Reset button
        self.reset_btn = QPushButton('Reset to Defaults')
        self.reset_btn.clicked.connect(self.reset_tuning)
        tuning.addWidget(self.reset_btn)
        
        # Future mode placeholder
        future_group = QGroupBox('Progressive Improvement')
        future_layout = QVBoxLayout(future_group)
        future_lbl = QLabel('COMING SOON')
        future_lbl.setAlignment(Qt.AlignCenter)
        future_lbl.setStyleSheet('color: #666; font-style: italic;')
        future_layout.addWidget(future_lbl)
        future_group.setEnabled(False)
        future_group.setStyleSheet("""
            QGroupBox { color: #666; border-color: #444; }
            QGroupBox::title { color: #666; }
        """)
        tuning.addWidget(future_group)
        
        tuning.addStretch()
        
        # Store widgets for enabling/disabling
        self.tuning_widgets = [pd_group, auto_spd_group, self.width_group, bias_group, slowdown_group, smoothing_group, self.reset_btn]
        self.manual_widgets = [manual_group, speed_group, reverse_group]
        self.set_mode_controls(False)  # Start in manual mode
        
        tuning_scroll.setWidget(tuning_container)
        main.addWidget(tuning_scroll, stretch=1)
    
    def on_view_toggle(self, checked):
        self.show_debug_view = checked
        # Tell vision controller to turn debug on/off
        msg = Bool()
        msg.data = checked
        self.ros_node.debug_enabled_pub.publish(msg)
        if checked:
            self.view_toggle_btn.setText('Current view: OpenCV Pipeline (click to switch)')
        else:
            self.view_toggle_btn.setText('Current view: RAW Camera (click to switch)')
            
    def on_raw_image(self, img):
        self.last_raw_image = img
        if not self.show_debug_view:
            self.display_image(img)
    
    def on_debug_image(self, img):
        self.last_debug_image = img
        if self.show_debug_view:
            self.display_image(img)
    
    def display_image(self, img):
        """Display image in GUI label.
        
        Args:
            img: RGB numpy array
        """
        if img is None:
            return
        try:
            # Validate image
            if not hasattr(img, 'size') or img.size == 0:
                return
            
            # Handle grayscale conversion if needed
            if len(img.shape) == 2:
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)
            elif len(img.shape) != 3 or img.shape[2] != 3:
                return  # Invalid format
                
            h, w, c = img.shape
            if h == 0 or w == 0:
                return
            
            if not img.flags['C_CONTIGUOUS']:
                img = np.ascontiguousarray(img)
                
            bytes_per_line = c * w
            qimg = QImage(img.data, w, h, bytes_per_line, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qimg)
            self.camera_label.setPixmap(pixmap)
            
        except Exception:
            pass
    
    def keyPressEvent(self, e):
        if e.isAutoRepeat(): return
        k = e.key()
        if k in [Qt.Key_W, Qt.Key_Up]: self.keys_pressed.add(Qt.Key_W)
        elif k in [Qt.Key_S, Qt.Key_Down]: self.keys_pressed.add(Qt.Key_S)
        elif k in [Qt.Key_A, Qt.Key_Left]: self.keys_pressed.add(Qt.Key_A)
        elif k in [Qt.Key_D, Qt.Key_Right]: self.keys_pressed.add(Qt.Key_D)
        elif k == Qt.Key_Space: self.emergency_stop()
    
    def keyReleaseEvent(self, e):
        if e.isAutoRepeat(): return
        k = e.key()
        if k in [Qt.Key_W, Qt.Key_Up]: self.keys_pressed.discard(Qt.Key_W)
        elif k in [Qt.Key_S, Qt.Key_Down]: self.keys_pressed.discard(Qt.Key_S)
        elif k in [Qt.Key_A, Qt.Key_Left]: self.keys_pressed.discard(Qt.Key_A)
        elif k in [Qt.Key_D, Qt.Key_Right]: self.keys_pressed.discard(Qt.Key_D)
    
    def process_keys(self):
        if self.ros_node.autonomous_enabled:
            return  # Disable manual keys in autonomous mode
            
        # Keyboard inputs
        key_speed, key_steer = 0.0, 0.0
        if Qt.Key_W in self.keys_pressed: key_speed = self.max_speed
        elif Qt.Key_S in self.keys_pressed: key_speed = -self.max_reverse_speed
        if Qt.Key_A in self.keys_pressed: key_steer = 0.45
        elif Qt.Key_D in self.keys_pressed: key_steer = -0.45
        
        # Joystick inputs (from ROS node)
        joy_speed = self.ros_node.joy_speed
        joy_steer = self.ros_node.joy_steering
        joy_active = self.ros_node.joy_deadman_pressed
        
        # Joystick takes priority over keyboard
        if joy_active:
            final_speed = joy_speed
            final_steer = joy_steer
        elif key_speed != 0 or key_steer != 0:
            final_speed = key_speed
            final_steer = key_steer
        else:
            final_speed = 0.0
            final_steer = 0.0
            
        self.ros_node.set_manual_control(final_speed, final_steer)
    
    def reset_robot(self):
        """Reset robot to start line in simulation."""
        self.ros_node.reset_robot_pose()
        # Also stop the car
        self.ros_node.publish_drive(0.0, 0.0)
        self.keys_pressed.clear()
        self.ros_node.get_logger().info('Car position reset to start line')
    
    def emergency_stop(self):
        # Clear any key presses
        self.keys_pressed.clear()
        
        # Stop the car via ROS node
        self.ros_node.emergency_stop()
        
        # Reset all GUI states to manual mode
        self.auto_btn.setChecked(False)
        self.auto_btn.setText('ENTER AUTONOMOUS MODE')
        self.auto_start_btn.setChecked(False)
        self.auto_start_btn.setText('▶ START DRIVING')
        self.auto_start_btn.setVisible(False)
        
        # Enable manual controls, disable tuning
        self.set_mode_controls(False)
        
        # Update status displays
        self.auto_status.setText('EMERGENCY STOP - Now in manual mode')
        self.status_label.setText('⚠ EMERGENCY STOP ⚠')
        self.status_label.setStyleSheet("background-color: #cc0000; padding: 12px; border-radius: 6px; color: white; font-weight: bold;")
        
        # Reset status message after 3 seconds
        QTimer.singleShot(3000, self.reset_status)
    
    def reset_status(self):
        # Check current mode and set appropriate status
        if self.ros_node.autonomous_running:
            self.status_label.setText('Status: Autonomous Driving')
        elif self.ros_node.autonomous_enabled:
            self.status_label.setText('Status: Autonomous Ready')
        else:
            self.status_label.setText('Status: Manual Mode - Ready')
        self.status_label.setStyleSheet("background-color: #2a2a2a; padding: 12px; border-radius: 6px; color: #ff4444; font-weight: bold;")
    
    def update_status(self, s):
        self.status_label.setText(f'Status: {s}')
    
    def update_lap(self, lap_count, lap_time):
        self.lap_count_lbl.setText(f'Lap: {lap_count}')
        best = self.ros_node.best_lap_time
        if best < float('inf'):
            self.lap_time_lbl.setText(f'Last: {lap_time:.2f}s  Best: {best:.2f}s')
        else:
            self.lap_time_lbl.setText(f'Last: {lap_time:.2f}s  Best: --')
    
    def update_joystick(self, connected, deadman, speed, steering):
        if connected:
            if deadman:
                self.joy_status_lbl.setText(f'Joystick: ACTIVE (LB held)')
                self.joy_status_lbl.setStyleSheet('color: #00ff00; font-size: 12px; font-weight: bold; margin-top: 8px;')
            else:
                self.joy_status_lbl.setText(f'Joystick: Ready (hold LB to drive)')
                self.joy_status_lbl.setStyleSheet('color: #ffaa00; font-size: 12px; margin-top: 8px;')
        else:
            self.joy_status_lbl.setText('Joystick: Not connected')
            self.joy_status_lbl.setStyleSheet('color: #888; font-size: 12px; margin-top: 8px;')
    
    def update_ui(self):
        self.speed_lbl.setText(f'Speed: {self.ros_node.current_speed:.2f} m/s')
        self.steer_lbl.setText(f'Steering: {self.ros_node.current_steering:.2f} rad')
        self.debug_label.setText(f'CMD Count: {self.ros_node.cmd_count} | Mode: DIRECT VESC')
    
    def on_auto_toggle(self, checked):
        self.ros_node.set_autonomous(checked)
        self.auto_btn.setText('EXIT AUTONOMOUS MODE' if checked else 'ENTER AUTONOMOUS MODE')
        self.auto_start_btn.setVisible(checked)  # Show/hide start button
        
        if checked:
            self.keys_pressed.clear()
            self.auto_status.setText('Ready - Tune parameters, then click START')
            self.set_mode_controls(True)  # Enable tuning
        else:
            # Exiting autonomous mode
            self.auto_start_btn.setChecked(False)
            self.auto_start_btn.setText('> START DRIVING')
            self.auto_status.setText('Manual mode - use WASD controls')
            self.set_mode_controls(False)  # Disable tuning, enable manual
    
    def on_auto_start_toggle(self, checked):
        self.ros_node.set_autonomous_start(checked)
        if checked:
            self.auto_start_btn.setText('|| PAUSE DRIVING')
            self.auto_status.setText('Driving autonomously - adjust parameters live')
        else:
            self.auto_start_btn.setText('> START DRIVING')
            self.auto_status.setText('Paused - Tune parameters, then resume')
    
    def on_speed_change(self, v):
        self.max_speed = v / 10.0
        # Sync joystick max speed with slider
        self.ros_node.joy_max_speed = self.max_speed
        
        if self.max_speed <= 1.0:
            self.speed_limit_lbl.setText(f'Max: {self.max_speed:.1f} m/s (SAFE)')
            self.speed_limit_lbl.setStyleSheet('font-size: 18px; font-weight: bold; color: #00aa00;')
        elif self.max_speed <= 2.0:
            self.speed_limit_lbl.setText(f'Max: {self.max_speed:.1f} m/s (MODERATE)')
            self.speed_limit_lbl.setStyleSheet('font-size: 18px; font-weight: bold; color: #ffaa00;')
        else:
            self.speed_limit_lbl.setText(f'Max: {self.max_speed:.1f} m/s (FAST!)')
            self.speed_limit_lbl.setStyleSheet('font-size: 18px; font-weight: bold; color: #ff4444;')
    
    def on_reverse_change(self, v):
        self.max_reverse_speed = v / 100.0
        if self.max_reverse_speed <= 0.5:
            self.reverse_limit_lbl.setText(f'Max Reverse: {self.max_reverse_speed:.2f} m/s (SAFE)')
            self.reverse_limit_lbl.setStyleSheet('font-size: 16px; font-weight: bold; color: #00aa00;')
        elif self.max_reverse_speed <= 1.0:
            self.reverse_limit_lbl.setText(f'Max Reverse: {self.max_reverse_speed:.2f} m/s (MODERATE)')
            self.reverse_limit_lbl.setStyleSheet('font-size: 16px; font-weight: bold; color: #ffaa00;')
        else:
            self.reverse_limit_lbl.setText(f'Max Reverse: {self.max_reverse_speed:.2f} m/s (FAST!)')
            self.reverse_limit_lbl.setStyleSheet('font-size: 16px; font-weight: bold; color: #ff4444;')
    
    # Mode toggle removed - only SIMPLE mode supported

    def on_pd_change(self):
        kp = self.kp_slider.value() / 100.0
        kd = self.kd_slider.value() / 100.0
        self.kp_lbl.setText(f'{kp:.2f}')
        self.kd_lbl.setText(f'{kd:.2f}')
        self.ros_node.publish_pd(kp, kd)
    
    def on_auto_speed_change(self, v):
        speed = v / 10.0
        self.auto_speed_lbl.setText(f'{speed:.1f} m/s')
        self.ros_node.publish_auto_speed(speed)
    
    def on_width_change(self, v):
        self.width_lbl.setText(f'{v} px')
        self.ros_node.publish_track_width(v)
    
    def on_bias_change(self, v):
        bias = v / 100.0  # Convert to radians (-0.20 to +0.20)
        if bias < -0.01:
            self.bias_lbl.setText(f'{bias:.2f} (LEFT)')
            self.bias_lbl.setStyleSheet('font-weight: bold; color: #ffaa00;')
        elif bias > 0.01:
            self.bias_lbl.setText(f'{bias:.2f} (RIGHT)')
            self.bias_lbl.setStyleSheet('font-weight: bold; color: #ffaa00;')
        else:
            self.bias_lbl.setText('0.00 (center)')
            self.bias_lbl.setStyleSheet('font-weight: bold; color: #00aa00;')
        self.ros_node.publish_steering_bias(bias)
    
    def on_slowdown_change(self, v):
        slowdown = v / 100.0  # Convert to 0.0-1.0
        if slowdown <= 0.2:
            self.slowdown_lbl.setText(f'{v}% (SPEED DEMON)')
            self.slowdown_lbl.setStyleSheet('font-weight: bold; color: #ff4444;')
        elif slowdown <= 0.5:
            self.slowdown_lbl.setText(f'{v}% (Aggressive)')
            self.slowdown_lbl.setStyleSheet('font-weight: bold; color: #ffaa00;')
        elif slowdown <= 0.7:
            self.slowdown_lbl.setText(f'{v}% (Normal)')
            self.slowdown_lbl.setStyleSheet('font-weight: bold; color: #00aa00;')
        else:
            self.slowdown_lbl.setText(f'{v}% (Cautious)')
            self.slowdown_lbl.setStyleSheet('font-weight: bold; color: #00aaff;')
        self.ros_node.publish_turn_slowdown(slowdown)
    
    def on_smoothing_change(self, v):
        alpha = v / 100.0  # Convert to 0.30-0.90
        if alpha <= 0.45:
            self.smoothing_lbl.setText(f'{alpha:.2f} (Very Smooth)')
            self.smoothing_lbl.setStyleSheet('font-weight: bold; color: #00aaff;')
        elif alpha <= 0.60:
            self.smoothing_lbl.setText(f'{alpha:.2f} (Balanced)')
            self.smoothing_lbl.setStyleSheet('font-weight: bold; color: #00aa00;')
        elif alpha <= 0.75:
            self.smoothing_lbl.setText(f'{alpha:.2f} (Responsive)')
            self.smoothing_lbl.setStyleSheet('font-weight: bold; color: #ffaa00;')
        else:
            self.smoothing_lbl.setText(f'{alpha:.2f} (Very Responsive)')
            self.smoothing_lbl.setStyleSheet('font-weight: bold; color: #ff4444;')
        self.ros_node.publish_smoothing_alpha(alpha)
    
    # HSV change handler - commented out with HSV sliders
    # def on_hsv_change(self):
    #     h_min = self.h_min_slider.value()
    #     h_max = self.h_max_slider.value()
    #     s_min = self.s_min_slider.value()
    #     v_min = self.v_min_slider.value()
    #     self.h_min_lbl.setText(str(h_min))
    #     self.h_max_lbl.setText(str(h_max))
    #     self.s_min_lbl.setText(str(s_min))
    #     self.v_min_lbl.setText(str(v_min))
    #     self.ros_node.publish_hsv(h_min, h_max, s_min, v_min)
    
    def set_mode_controls(self, auto_mode):
        # Tuning controls (only in AUTO mode)
        tuning_style_disabled = '''
            QGroupBox { color: #555; border-color: #333; }
            QGroupBox::title { color: #555; }
            QLabel { color: #555; }
            QSlider::groove:horizontal { background: #222; border-color: #333; }
            QSlider::handle:horizontal { background: #555; border-color: #444; }
        '''
        for widget in self.tuning_widgets:
            widget.setEnabled(auto_mode)
            widget.setStyleSheet('' if auto_mode else tuning_style_disabled)
        
        # Manual controls (only in MANUAL mode)
        manual_style_disabled = '''
            QGroupBox { color: #555; border-color: #333; }
            QGroupBox::title { color: #555; }
            QLabel { color: #555; }
            QPushButton { color: #555; background-color: #1a1a1a; border-color: #333; }
            QSlider::groove:horizontal { background: #222; border-color: #333; }
            QSlider::handle:horizontal { background: #555; border-color: #444; }
        '''
        for widget in self.manual_widgets:
            widget.setEnabled(not auto_mode)
            widget.setStyleSheet('' if not auto_mode else manual_style_disabled)
    
    def reset_tuning(self):
        # Reset all tuning to defaults
        self.kp_slider.setValue(85)
        self.kd_slider.setValue(20)  # Updated to 0.20
        self.auto_speed_slider.setValue(15)
        self.width_slider.setValue(450)
        self.bias_slider.setValue(0)  # Reset steering bias to center
        self.slowdown_slider.setValue(35)  # Reset turn slowdown to 35%
        self.smoothing_slider.setValue(55)  # Reset smoothing alpha to 0.55
        # HSV sliders commented out
        # self.h_min_slider.setValue(35)
        # self.h_max_slider.setValue(90)
        # self.s_min_slider.setValue(50)
        # self.v_min_slider.setValue(50)


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    signals = RosSignals()
    ros_node = CarControlNode(signals)
    window = ControlGUI(ros_node)
    window.show()
    
    ros_thread = threading.Thread(target=lambda: rclpy.spin(ros_node), daemon=True)
    ros_thread.start()
    
    code = app.exec_()
    ros_node.emergency_stop()
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
