#!/usr/bin/env python3
"""
Formula-Tron Settings
=====================
All tunable values in one place.
"""

# ROS Topics
CAMERA_TOPIC = '/camera/color/image_raw'
MOTOR_TOPIC = '/commands/motor/speed'
SERVO_TOPIC = '/commands/servo/position'

# VESC Motor Controller (don't change unless recalibrating)
VESC_SPEED_TO_ERPM_GAIN = 4614.0
VESC_SPEED_TO_ERPM_OFFSET = 0.0
VESC_STEERING_TO_SERVO_GAIN = -1.2135
VESC_STEERING_TO_SERVO_OFFSET = 0.5304

# Steering Control
KP_DEFAULT = 0.85           # Steering strength (higher = sharper turns)
KD_DEFAULT = 0.20           # Smoothness (higher = less wobbling)
MAX_STEERING_ANGLE = 0.45   # Max steering (radians)
MAX_STEERING_RATE = 2.5     # Max steering change per second (rad/s)
STEERING_BIAS_DEFAULT = 0.0 # Offset for camera misalignment

# Speed
BASE_SPEED = 1.5            # Default speed (m/s)
TURN_SLOWDOWN = 0.35        # How much to slow in turns (0=none, 1=full stop)

# Lane Detection
TRACK_WIDTH_PX = 550        # Expected pixel width between lanes (increased for wider track)
ROI_HEIGHT_RATIO = 0.4      # Use bottom 40% of camera

# Color Settings (HSV for green tape)
HSV_H_MIN = 35              # Green hue minimum
HSV_H_MAX = 90              # Green hue maximum
HSV_S_MIN = 50              # Saturation minimum
HSV_V_MIN = 50              # Brightness minimum

# Smoothing (lower = smoother but slower response)
TARGET_SMOOTHING_ALPHA = 0.55  # 0.55 = 55% new, 45% old

# Safety
MAX_CONSECUTIVE_ERRORS = 10   # Stop after this many failures
VISION_TIMEOUT_SEC = 2.0      # Stop if no frames for 2 seconds
FRAME_DROP_WARNING_INTERVAL = 1.0

# Debug View
DEBUG_ENABLED_DEFAULT = False # Off by default (saves CPU)
DEBUG_FRAME_SKIP = 10         # Only publish every 10th frame (reduce CPU load)

# Lap Counting
MIN_LAP_TIME = 5.0  # Minimum seconds between laps (prevents double-counting)
