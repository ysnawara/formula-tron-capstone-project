#!/usr/bin/env python3
"""
Formula-Tron Vision Controller

Main ROS 2 node that processes camera images and controls the F1TENTH car.
Implements vision-based lane following using classic PD control:

- SIMPLE Mode: Classic PD control using histogram peak detection
  - Fast and reliable for straight tracks
  - Uses pixel-based error calculation
  - Good for testing and tuning

Features:
- Real-time lane detection using HSV color filtering
- Safety watchdog timer (stops on vision failure)
- Configurable tuning parameters via ROS topics
- Debug visualization pipeline
- Lap counting via IMU integration
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String
from sensor_msgs.msg import Imu
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import math

from . import config
from .utils.lane_detection import LaneDetector, LaneDetectionResult
from .utils.safety import (
    SafetyValidator,
    WatchdogTimer,
    ExponentialMovingAverage,
    ConnectionMonitor,
    safe_normalize
)

class VisionController(Node):
    def __init__(self):
        super().__init__('formula_tron_vision')

        # Topics (from config)
        self.camera_topic = self.declare_parameter('camera_topic', config.CAMERA_TOPIC).value
        self.motor_topic = config.MOTOR_TOPIC
        self.servo_topic = config.SERVO_TOPIC
        
        # VESC Parameters (from config)
        self.speed_to_erpm_gain = config.VESC_SPEED_TO_ERPM_GAIN
        self.speed_to_erpm_offset = config.VESC_SPEED_TO_ERPM_OFFSET
        self.steering_to_servo_gain = config.VESC_STEERING_TO_SERVO_GAIN
        self.steering_to_servo_offset = config.VESC_STEERING_TO_SERVO_OFFSET
        
        # Tuning parameters (can be changed from GUI)
        self.declare_parameter('kp', config.KP_DEFAULT)
        self.declare_parameter('kd', config.KD_DEFAULT)
        self.declare_parameter('base_speed', config.BASE_SPEED)
        self.declare_parameter('turn_slowdown', config.TURN_SLOWDOWN)
        self.declare_parameter('track_width', config.TRACK_WIDTH_PX)
        self.declare_parameter('steering_bias', config.STEERING_BIAS_DEFAULT)
        
        # HSV Defaults (from config)
        self.declare_parameter('hsv_h_min', config.HSV_H_MIN)
        self.declare_parameter('hsv_h_max', config.HSV_H_MAX)
        self.declare_parameter('hsv_s_min', config.HSV_S_MIN)
        self.declare_parameter('hsv_v_min', config.HSV_V_MIN)
        
        # State variables
        self.autonomous_enabled = False
        self.autonomous_running = False
        self.first_run = True  # Flag to handle initial controller state
        self.control_mode = "SIMPLE"  # Only SIMPLE mode supported
        
        self.kp = self.get_parameter('kp').value
        self.kd = self.get_parameter('kd').value
        self.base_speed = self.get_parameter('base_speed').value
        self.turn_slowdown = self.get_parameter('turn_slowdown').value
        self.expected_width = self.get_parameter('track_width').value
        self.steering_bias = self.get_parameter('steering_bias').value
        
        # HSV
        h_min = self.get_parameter('hsv_h_min').value
        h_max = self.get_parameter('hsv_h_max').value
        s_min = self.get_parameter('hsv_s_min').value
        v_min = self.get_parameter('hsv_v_min').value
        self.hsv_lower = np.array([h_min, s_min, v_min])
        self.hsv_upper = np.array([h_max, 255, 255])
        
        # Control vars
        self.prev_error = 0.0
        self.last_time = time.time()
        self.last_steering = 0.0  # For rate limiting
        self.current_speed = 0.0
        self.current_steering = 0.0
        
        # Initialize Utility Modules
        self.lane_detector = LaneDetector(
            hsv_lower=np.array([h_min, s_min, v_min]),
            hsv_upper=np.array([h_max, 255, 255]),
            track_width=self.expected_width,
            roi_ratio=config.ROI_HEIGHT_RATIO,
        )
        self.target_smoother = ExponentialMovingAverage(
            alpha=config.TARGET_SMOOTHING_ALPHA,
            max_jump=150
        )
        self.safety_validator = SafetyValidator()
        self.watchdog = WatchdogTimer(
            timeout=config.VISION_TIMEOUT_SEC,
            max_consecutive_errors=config.MAX_CONSECUTIVE_ERRORS,
        )
        self.camera_monitor = ConnectionMonitor(
            timeout=1.0,
            frame_drop_threshold=config.FRAME_DROP_WARNING_INTERVAL,
        )
        
        # Lap Counting
        self.lap_count = 0
        self.cumulative_yaw = 0.0
        self.last_lap_time = time.time()
        self.lap_start_time = time.time()
        self.best_lap_time = float('inf')
        self.last_imu_time = None
        self.min_lap_time = 5.0
        
        # Debug image control
        self.debug_enabled = config.DEBUG_ENABLED_DEFAULT
        self.debug_frame_skip = config.DEBUG_FRAME_SKIP
        self.debug_frame_counter = 0

        # ROS Setup
        self.bridge = CvBridge()
        # Camera uses BEST_EFFORT for real-time performance (drops frames if needed)
        # Small depth buffer to reduce latency
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=3  # Reduced from 5 for lower latency
        )
        
        # Subscribers
        self.image_sub = self.create_subscription(Image, self.camera_topic, self.image_callback, camera_qos)
        self.auto_sub = self.create_subscription(Bool, '/autonomous_enabled', self.auto_callback, 10)
        self.auto_start_sub = self.create_subscription(Bool, '/autonomous_start', self.auto_start_callback, 10)
        
        # Tuning Subs
        self.pd_sub = self.create_subscription(Float64MultiArray, '/tuning/pd', self.pd_callback, 10)
        self.hsv_sub = self.create_subscription(Float64MultiArray, '/tuning/hsv', self.hsv_callback, 10)
        self.speed_sub = self.create_subscription(Float64, '/tuning/auto_speed', self.speed_callback, 10)
        self.width_sub = self.create_subscription(Float64, '/tuning/track_width', self.width_callback, 10)
        self.bias_sub = self.create_subscription(Float64, '/tuning/steering_bias', self.bias_callback, 10)
        self.slowdown_sub = self.create_subscription(Float64, '/tuning/turn_slowdown', self.slowdown_callback, 10)
        self.smoothing_sub = self.create_subscription(Float64, '/tuning/smoothing_alpha', self.smoothing_callback, 10)
        self.mode_sub = self.create_subscription(String, '/tuning/control_mode', self.mode_callback, 10)
        self.debug_sub = self.create_subscription(Bool, '/debug_enabled', self.debug_callback, 10)
        
        # IMU Subs (Lap Timer)
        self.imu_sub1 = self.create_subscription(Imu, '/sensors/imu', self.imu_callback, 10)
        self.imu_sub2 = self.create_subscription(Imu, '/camera/imu', self.imu_callback, 10)

        # Publishers
        # Control commands use RELIABLE QoS
        control_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1  # Only need latest command
        )
        self.motor_pub = self.create_publisher(Float64, self.motor_topic, control_qos)
        self.servo_pub = self.create_publisher(Float64, self.servo_topic, control_qos)
        
        # Debug images use BEST_EFFORT (non-critical, can drop frames)
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2  # Small buffer for debug visualization
        )
        self.debug_pub = self.create_publisher(Image, '/vision_debug', debug_qos)
        self.lap_pub = self.create_publisher(Int32, '/lap_count', 10)
        self.lap_time_pub = self.create_publisher(Float64, '/lap_time', 10)
        
        # Control Timer
        self.control_timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info(f'Vision Controller Started (Mode: {self.control_mode})')

    def process_lane_lines(self, frame):
        """Find lane lines using current mode.
        
        Args:
            frame: Input camera frame (BGR numpy array)
            
        Returns:
            LaneDetectionResult: Detection result with target position and status
        """
        try:
            # Validate input frame
            if frame is None or not hasattr(frame, 'shape') or len(frame.shape) < 2:
                raise ValueError("Invalid frame: None or invalid shape")
            
            if frame.size == 0:
                raise ValueError("Invalid frame: Empty")
            
            h, w = frame.shape[:2]
            if h < 10 or w < 10:
                raise ValueError(f"Frame too small: {w}x{h}")
            
            return self.lane_detector.detect(frame, mode=self.control_mode)
        except Exception as e:
            # Return safe default object with error status
            self.get_logger().warn(f'Lane detection error: {e}', throttle_duration_sec=2.0)
            h, w = (480, 640)  # Safe defaults
            if frame is not None and hasattr(frame, 'shape') and len(frame.shape) >= 2:
                h, w = frame.shape[:2]
            safe_mask = np.zeros((max(h//4, 10), max(w, 10), 1), dtype=np.uint8)
            safe_hist = np.zeros(max(w, 10), dtype=np.float32)
            return LaneDetectionResult(
                target_x=None, left_peak=None, right_peak=None,
                mask=safe_mask, histogram=safe_hist,
                all_peaks=np.array([], dtype=np.int32), used_peaks=np.array([], dtype=np.int32),
                status=f"ERROR: {str(e)}"
            )
    
    def image_callback(self, msg):
        """Process image and calculate controls."""
        if self.watchdog.should_stop() and self.autonomous_running:
            self.get_logger().error('Watchdog timeout - stopping', throttle_duration_sec=2.0)
            self.autonomous_running = False
            self.autonomous_enabled = False
            self.publish_drive(0.0, 0.0)
            return
        
        # Check connection
        self.camera_monitor.on_frame()
        
        try:
            # Decode
            try:
                frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            except Exception as e:
                self.watchdog.on_error()
                return
            
            if not self.safety_validator.validate_frame(frame):
                self.watchdog.on_error()
                return
            
            h, w = frame.shape[:2]
            center_x = w // 2
        
            # Detect
            try:
                result = self.process_lane_lines(frame)
            except Exception as e:
                self.watchdog.on_error()
                self.get_logger().error(f'Detection failed: {e}')
                return # Skip frame
            
            target_x = result.target_x
            
            # Smoothing
            if target_x is not None:
                target_x = self.target_smoother.update(target_x)
            else:
                smoothed = self.target_smoother.get()
                target_x = smoothed if smoothed is not None else center_x
            
            # Control Logic
            steering = 0.0
            speed = 0.0
            
            # Reset controller state on first run to prevent derivative kick and rate limiting issues
            if self.first_run:
                init_error = safe_normalize(target_x, center_x, w / 2.0)
                self.prev_error = init_error
                self.last_steering = 0.0  # Start from neutral steering
                self.last_time = time.time()  # Reset time reference
                self.first_run = False
                self.get_logger().info(f'First run init: error={init_error:.3f}, target_x={target_x:.1f}')
            
            try:
                now = time.time()
                dt = max(now - self.last_time, 0.001)
                dt = min(dt, 1.0)
                
                # --- CONTROL MODE SELECTION ---
                # Classic PD Control (Pixel based)
                error = safe_normalize(target_x, center_x, w / 2.0)
                d_error = (error - self.prev_error) / dt
                d_error = max(-10.0, min(10.0, d_error)) # Limit D term
                
                self.prev_error = error
                steering = -(self.kp * error + self.kd * d_error) - self.steering_bias
                
                # Global limits and rate limiting
                max_steer = config.MAX_STEERING_ANGLE
                steering = max(-max_steer, min(max_steer, steering))
                
                if np.isnan(steering) or np.isinf(steering): steering = 0.0
                
                # Rate Limiting
                max_change = config.MAX_STEERING_RATE * dt
                delta = steering - self.last_steering
                if abs(delta) > max_change:
                    steering = self.last_steering + max_change * (1.0 if delta > 0 else -1.0)
                self.last_steering = steering
                self.last_time = now
                
                # Speed Control
                turn_factor = abs(steering) / max_steer if max_steer > 0 else 0.0
                speed = self.base_speed * (1.0 - self.turn_slowdown * turn_factor)
                speed = max(0.5, min(5.0, speed))
                
            except Exception as e:
                self.watchdog.on_error()
                self.get_logger().error(f'Control logic failed: {e}')
                steering = 0.0
                speed = 0.0
            
            if self.autonomous_running:
                self.current_speed = speed
                self.current_steering = steering
            
            self.watchdog.on_success()
            
            # Debug Image (Only process if enabled - CPU intensive!)
            if self.debug_enabled:
                self.debug_frame_counter += 1
                if self.debug_frame_counter >= self.debug_frame_skip:
                    self.debug_frame_counter = 0
                    # Run in try-catch to never crash main control loop
                    try:
                        self.publish_debug_image(frame, result, target_x, center_x)
                    except Exception as e:
                        self.get_logger().warn(f'Debug image generation failed: {e}', throttle_duration_sec=5.0)
                
        except Exception as e:
            self.watchdog.on_error()
            self.get_logger().error(f'Image callback critical: {e}')

    def publish_debug_image(self, frame, result, target_x, center_x):
        """Generate and publish debug visualization grid.
        
        Only called every DEBUG_FRAME_SKIP frames to reduce CPU load.
        """
        try:
            h, w = frame.shape[:2]
            half_h, half_w = h // 2, w // 2
            
            # Use INTER_NEAREST for speed (no interpolation)
            # Top-Left: Raw
            tl = cv2.resize(frame, (half_w, half_h), interpolation=cv2.INTER_NEAREST)
            cv2.putText(tl, "RAW", (10, half_h-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 2)
            
            # Top-Right: Mask
            mask_display = cv2.cvtColor(result.mask, cv2.COLOR_GRAY2BGR)
            tr = cv2.resize(mask_display, (half_w, half_h), interpolation=cv2.INTER_NEAREST)
            cv2.putText(tr, "MASK", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 2)
            
            # Bottom-Left: Histogram
            bl = np.zeros((half_h, half_w, 3), dtype=np.uint8)
            if len(result.histogram) > 0:
                try:
                    hist_2d = result.histogram.reshape(1, -1).astype(np.float32)
                    hist_resized = cv2.resize(hist_2d, (half_w, 1), interpolation=cv2.INTER_LINEAR).flatten()
                    hist_max = np.max(hist_resized)
                    if hist_max > 0:
                        hist_norm = (hist_resized / hist_max * (half_h - 20)).astype(int)
                        for i in range(0, min(half_w, len(hist_norm)), 2):
                            val = min(hist_norm[i], half_h)
                            cv2.line(bl, (i, half_h), (i, half_h-val), (255, 0, 255), 1)
                except Exception:
                    pass
            
            # Draw ALL detected peaks (red lines on histogram)
            scale_x = half_w / w
            if len(result.all_peaks) > 0:
                for p in result.all_peaks:
                    px = int(p * scale_x)
                    if 0 <= px < half_w:
                        cv2.line(bl, (px, 0), (px, half_h), (0, 0, 255), 2)
                        
            cv2.putText(bl, f"HIST ({len(result.all_peaks)} peaks)", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 2)
            
            # Bottom-Right: Final
            br = cv2.resize(frame, (half_w, half_h), interpolation=cv2.INTER_NEAREST)
            
            # Draw Target
            if target_x is not None:
                scale_x = half_w / w
                tx = int(target_x * scale_x)
                cv2.line(br, (tx, 0), (tx, half_h), (0, 255, 0), 3)
                cv2.circle(br, (tx, half_h//2), 8, (0, 255, 0), -1)
            
            cv2.putText(br, "CONTROL", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 2)
            
            # Combine
            top = np.hstack((tl, tr))
            bottom = np.hstack((bl, br))
            grid = np.vstack((top, bottom))
            
            # Status Bar
            cv2.rectangle(grid, (5, 5), (350, 60), (0,0,0), -1)
            cv2.putText(grid, f"MODE: {self.control_mode} | {result.status}", (10, 25), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
            cv2.putText(grid, f"STR: {self.current_steering:.2f} SPD: {self.current_speed:.1f}", (10, 50), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)
            
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(grid, "bgr8"))
            
        except Exception:
            pass

    def control_loop(self):
        if self.autonomous_running:
            self.publish_drive(self.current_speed, self.current_steering)

    def publish_drive(self, speed, steering):
        """Publish drive commands to VESC.
        
        Args:
            speed: Desired speed in m/s
            steering: Desired steering angle in radians
        """
        try:
            # Validate inputs
            if np.isnan(speed) or np.isinf(speed):
                self.get_logger().warn(f'Invalid speed: {speed}', throttle_duration_sec=1.0)
                speed = 0.0
            if np.isnan(steering) or np.isinf(steering):
                self.get_logger().warn(f'Invalid steering: {steering}', throttle_duration_sec=1.0)
                steering = 0.0
            
            # Convert to VESC commands
            erpm = self.speed_to_erpm_gain * speed + self.speed_to_erpm_offset
            servo = self.steering_to_servo_gain * steering + self.steering_to_servo_offset
            servo = max(0.15, min(0.85, servo))  # Safety limits
            
            # Publish commands
            self.motor_pub.publish(Float64(data=float(erpm)))
            self.servo_pub.publish(Float64(data=float(servo)))
        except Exception as e:
            self.get_logger().error(f'Failed to publish drive command: {e}', throttle_duration_sec=1.0)

    def auto_callback(self, msg):
        self.autonomous_enabled = msg.data
        if not self.autonomous_enabled:
            self.autonomous_running = False
            self.publish_drive(0.0, 0.0)
            self.target_smoother.reset()

    def auto_start_callback(self, msg):
        if self.autonomous_enabled:
            self.autonomous_running = msg.data
            if self.autonomous_running:
                self.watchdog.reset()
                # Don't hard-reset smoother - let it continue from current state
                # This prevents discontinuity between smoothed and raw values
                # Only reset if smoother has no value (first ever run)
                if self.target_smoother.get() is None:
                    self.target_smoother.reset()
                self.first_run = True
                self.get_logger().info('Autonomous started - controller state will initialize on first frame')
            else:
                self.publish_drive(0.0, 0.0)

    # Callbacks
    def pd_callback(self, msg): 
        if len(msg.data) >= 2: self.kp, self.kd = msg.data[0], msg.data[1]
    def hsv_callback(self, msg):
        if len(msg.data) >= 4:
            self.hsv_lower = np.array([msg.data[0], msg.data[2], msg.data[3]])
            self.hsv_upper = np.array([msg.data[1], 255, 255])
            self.lane_detector.update_hsv(int(msg.data[0]), int(msg.data[1]), int(msg.data[2]), int(msg.data[3]))
    def speed_callback(self, msg): self.base_speed = msg.data
    def width_callback(self, msg): 
        self.expected_width = int(msg.data)
        self.lane_detector.update_track_width(int(msg.data))
    def bias_callback(self, msg): self.steering_bias = msg.data
    def slowdown_callback(self, msg): self.turn_slowdown = max(0.0, min(1.0, msg.data))
    def smoothing_callback(self, msg): 
        self.target_smoother.set_alpha(max(0.0, min(1.0, msg.data)))
    def mode_callback(self, msg):
        # Only SIMPLE mode is supported, ignore mode changes
        if msg.data != "SIMPLE":
            self.get_logger().warn(f"Ignoring unsupported control mode: {msg.data} (only SIMPLE supported)")
    def debug_callback(self, msg): self.debug_enabled = msg.data
    def imu_callback(self, msg): 
        if not self.autonomous_running: return
        yaw_rate = msg.angular_velocity.z
        if math.isnan(yaw_rate): return
        
        now = time.time()
        if self.last_imu_time is None:
            self.last_imu_time = now
            return
        dt = now - self.last_imu_time
        self.last_imu_time = now
        
        if dt > 1.0: return
        
        self.cumulative_yaw += math.degrees(yaw_rate * dt)
        
        if abs(self.cumulative_yaw) >= 350 and (now - self.last_lap_time) > self.min_lap_time:
            self.lap_count += 1
            lap_time = now - self.lap_start_time
            if lap_time < self.best_lap_time: self.best_lap_time = lap_time
            
            self.lap_pub.publish(Int32(data=self.lap_count))
            self.lap_time_pub.publish(Float64(data=lap_time))
            
            self.cumulative_yaw = 0.0
            self.last_lap_time = now
            self.lap_start_time = now

def main(args=None):
    rclpy.init(args=args)
    node = VisionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
