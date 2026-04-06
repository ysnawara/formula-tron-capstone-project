#!/usr/bin/env python3
"""
Unit tests for configuration values.

Ensures all config values are valid and within expected ranges.
"""

import pytest
from formula_tron import config


class TestConfig:
    """Test suite for config module."""
    
    def test_topics_defined(self):
        """Test that all ROS topics are defined."""
        assert config.CAMERA_TOPIC is not None
        assert config.MOTOR_TOPIC is not None
        assert config.SERVO_TOPIC is not None
        assert isinstance(config.CAMERA_TOPIC, str)
        assert isinstance(config.MOTOR_TOPIC, str)
        assert isinstance(config.SERVO_TOPIC, str)
    
    def test_vesc_parameters(self):
        """Test VESC conversion parameters."""
        assert config.VESC_SPEED_TO_ERPM_GAIN > 0
        assert config.VESC_STEERING_TO_SERVO_GAIN != 0
        assert isinstance(config.VESC_SPEED_TO_ERPM_GAIN, float)
        assert isinstance(config.VESC_STEERING_TO_SERVO_GAIN, float)
    
    def test_control_parameters(self):
        """Test control parameters are valid."""
        assert config.KP_DEFAULT > 0
        assert config.KD_DEFAULT >= 0
        assert config.MAX_STEERING_ANGLE > 0
        assert config.MAX_STEERING_RATE > 0
        assert 0 <= config.TURN_SLOWDOWN <= 1
    
    def test_lane_detection_parameters(self):
        """Test lane detection parameters."""
        assert config.TRACK_WIDTH_PX > 0
        assert 0 < config.ROI_HEIGHT_RATIO < 1
        assert config.HSV_H_MIN < config.HSV_H_MAX
        assert 0 <= config.HSV_H_MIN <= 180
        assert 0 <= config.HSV_H_MAX <= 180
    
    def test_safety_parameters(self):
        """Test safety parameters."""
        assert config.MAX_CONSECUTIVE_ERRORS > 0
        assert config.VISION_TIMEOUT_SEC > 0
        assert config.DEBUG_FRAME_SKIP > 0


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
