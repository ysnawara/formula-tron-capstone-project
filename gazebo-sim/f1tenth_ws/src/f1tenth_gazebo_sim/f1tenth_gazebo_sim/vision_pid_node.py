#!/usr/bin/env python3
"""
Vision Lane Follower for F1TENTH Gazebo Sim.

Features:
1. Robust Contour Detection: Ignores pixel noise using area filtering.
2. Centroid Tracking: Tracks the 'mass' of the lane line for smoother signal.
3. PD Control: Proportional-Derivative controller for smooth lane centering.
4. Dynamic Speed: Adjusts speed based on steering angle for safe cornering.
5. Built-in Camera Display: Shows camera feed with lane detection overlay.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from ackermann_msgs.msg import AckermannDriveStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import time


class IdealVisionController(Node):
    def __init__(self):
        super().__init__('ideal_vision_controller')

        # PD Control Parameters
        self.declare_parameter('kp', 0.8)   # Proportional gain
        self.declare_parameter('kd', 0.3)   # Derivative gain
        self.declare_parameter('base_speed', 3.5)  # Base speed
        
        # Display Parameters
        self.declare_parameter('show_camera', True)  # Show camera window
        self.declare_parameter('camera_window_width', 640)
        self.declare_parameter('camera_window_height', 480)
        self.declare_parameter('camera_window_x', 1700)  # Position right of Gazebo
        self.declare_parameter('camera_window_y', 50)

        self.kp = float(self.get_parameter('kp').value)
        self.kd = float(self.get_parameter('kd').value)
        self.base_speed = float(self.get_parameter('base_speed').value)
        
        # Display settings
        self.show_camera = self.get_parameter('show_camera').value
        self.cam_width = int(self.get_parameter('camera_window_width').value)
        self.cam_height = int(self.get_parameter('camera_window_height').value)
        self.cam_x = int(self.get_parameter('camera_window_x').value)
        self.cam_y = int(self.get_parameter('camera_window_y').value)
        self.window_initialized = False

        # Vision Config
        self.hsv_lower = np.array([35, 60, 60])   # slightly more permissible
        self.hsv_upper = np.array([90, 255, 255])
        self.roi_top_pct = 0.45  # Focus on the road ahead
        
        # Physics Limits
        self.max_steering_angle = 0.6  # ~34 degrees, safe for stability
        self.min_speed = 1.2  # Slow down properly in curves

        # PD State
        self.prev_error = 0.0
        self.last_time = time.time()
        
        # Smoothing
        self.last_steering = 0.0
        self.alpha = 0.6  # Steering smoothing factor

        # ROS Setup
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/front_camera/image_raw', self.image_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.debug_pub = self.create_publisher(Image, '/debug_image', 10)
        
        self.get_logger().info('--- Ideal 3D Vision Controller Started ---')
        if self.show_camera:
            self.get_logger().info(f'    Camera window: {self.cam_width}x{self.cam_height} at ({self.cam_x}, {self.cam_y})')

    def init_display_window(self):
        """Initialize OpenCV display window with proper size and position."""
        if self.show_camera and not self.window_initialized:
            cv2.namedWindow('F1Tenth Camera', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('F1Tenth Camera', self.cam_width, self.cam_height)
            cv2.moveWindow('F1Tenth Camera', self.cam_x, self.cam_y)
            self.window_initialized = True

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        h, w = frame.shape[:2]
        
        # 1. Region of Interest (ROI) - Bottom half of screen
        roi_top = int(h * self.roi_top_pct)
        roi = frame[roi_top:, :]
        
        # 2. Color Thresholding
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        
        # 3. Morphological Noise Removal
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # 4. Find Contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # Filter small noise blobs
        valid_contours = [c for c in contours if cv2.contourArea(c) > 50]
        
        img_center_x = w // 2
        lane_center = None
        left_point = None
        right_point = None
        
        # Sort contours by x-position to find left/right lines
        if valid_contours:
            # Get centroids of all lane blobs
            centroids = []
            for c in valid_contours:
                M = cv2.moments(c)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    centroids.append((cx, cy))
            
            # Find closest blob to left and right of center
            left_candidates = [pt for pt in centroids if pt[0] < img_center_x]
            right_candidates = [pt for pt in centroids if pt[0] > img_center_x]
            
            # Ideally we want the "inner" lines (closest to center)
            left_point = max(left_candidates, key=lambda p: p[0]) if left_candidates else None
            right_point = min(right_candidates, key=lambda p: p[0]) if right_candidates else None
            
            if left_point and right_point:
                # CURVE BIAS: When turning, stay closer to inner line (away from outer)
                # Detect curve by checking last steering magnitude
                turn_magnitude = abs(self.last_steering) / self.max_steering_angle
                
                if turn_magnitude > 0.15:  # We're in a curve
                    # Bias towards inner line (left for counter-clockwise oval)
                    # 0.4 = 40% from left, 60% from right = hug inner line
                    inner_bias = 0.4
                    lane_center = left_point[0] * (1.0 - inner_bias) + right_point[0] * inner_bias
                else:
                    # Straight section - stay centered
                    lane_center = (left_point[0] + right_point[0]) / 2.0
            elif left_point:
                lane_center = left_point[0] + 200  # Closer to inner when only seeing left
            elif right_point:
                lane_center = right_point[0] - 300 # Stay further from outer when only seeing right

        # 5. Control Logic
        steering = 0.0
        speed = 0.0
        
        if lane_center is not None:
            # Calculate error (-1.0 to 1.0)
            error = (lane_center - img_center_x) / (w / 2.0)
            
            # PID Calculation
            current_time = time.time()
            dt = current_time - self.last_time
            if dt == 0: dt = 0.033
            
            # P Term
            p_out = self.kp * error
            
            # D Term (Damping)
            derivative = (error - self.prev_error) / dt
            d_out = self.kd * derivative
            
            # Output
            steering = -(p_out + d_out)  # Negative to correct error
            
            # Update state
            self.prev_error = error
            self.last_time = current_time
            
            # Smooth it
            steering = self.alpha * steering + (1.0 - self.alpha) * self.last_steering
            steering = np.clip(steering, -self.max_steering_angle, self.max_steering_angle)
            self.last_steering = steering
            
            # Dynamic Speed - brake HARD for turns
            turn_intensity = abs(steering) / self.max_steering_angle
            speed = self.base_speed * (1.0 - 0.7 * turn_intensity) # 70% slowdown in max turn
            speed = max(speed, self.min_speed)
            
            self.publish_drive(speed, steering)
            self.publish_debug(roi, mask, lane_center, img_center_x)
            
        else:
            # Stop if lost
            self.publish_drive(0.0, 0.0)
        
        # 6. Display camera feed with overlay
        if self.show_camera:
            self.display_camera(frame, roi_top, lane_center, left_point, right_point, 
                              img_center_x, speed, steering)

    def display_camera(self, frame, roi_top, lane_center, left_point, right_point, 
                      img_center_x, speed, steering):
        """Display camera feed with lane detection overlay."""
        self.init_display_window()
        
        display = frame.copy()
        h, w = display.shape[:2]
        
        # Draw ROI line
        cv2.line(display, (0, roi_top), (w, roi_top), (255, 255, 0), 1)
        
        # Draw center line
        cv2.line(display, (img_center_x, roi_top), (img_center_x, h), (0, 255, 255), 2)
        
        # Draw detected points (offset by roi_top)
        if left_point:
            pt = (left_point[0], left_point[1] + roi_top)
            cv2.circle(display, pt, 8, (255, 0, 0), -1)  # Blue for left
            cv2.putText(display, 'L', (pt[0]-5, pt[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
        
        if right_point:
            pt = (right_point[0], right_point[1] + roi_top)
            cv2.circle(display, pt, 8, (0, 0, 255), -1)  # Red for right
            cv2.putText(display, 'R', (pt[0]-5, pt[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        
        # Draw lane center target
        if lane_center:
            cv2.circle(display, (int(lane_center), h - 50), 12, (0, 255, 0), -1)
            cv2.line(display, (int(lane_center), roi_top), (int(lane_center), h), (0, 255, 0), 2)
        
        # Draw steering indicator
        steer_x = int(img_center_x + steering * 200)
        cv2.arrowedLine(display, (img_center_x, 30), (steer_x, 30), (0, 255, 255), 3)
        
        # Status text
        status_color = (0, 255, 0) if lane_center else (0, 0, 255)
        status_text = "TRACKING" if lane_center else "LOST"
        cv2.putText(display, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        cv2.putText(display, f"Speed: {speed:.1f} m/s", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(display, f"Steer: {steering:.2f} rad", (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        
        # Show
        cv2.imshow('F1Tenth Camera', display)
        cv2.waitKey(1)

    def publish_drive(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        self.drive_pub.publish(msg)

    def publish_debug(self, roi, mask, lane_center, img_center_x):
        try:
            debug_img = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            cv2.line(debug_img, (int(img_center_x), 0), (int(img_center_x), roi.shape[0]), (0, 255, 255), 2)
            if lane_center:
                cv2.circle(debug_img, (int(lane_center), roi.shape[0]//2), 10, (0, 255, 0), -1)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8'))
        except Exception:
            pass  # Silently ignore debug publish failures


def main(args=None):
    rclpy.init(args=args)
    node = IdealVisionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
