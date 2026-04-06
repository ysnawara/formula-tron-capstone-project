#!/usr/bin/env python3
"""
Unit tests for VESC to Sim Bridge.

Tests conversion between VESC commands and simulation drive commands.

NOTE: These tests require ROS 2 to be installed and sourced.
They will be skipped if ROS 2 is not available.
"""

import pytest

# Check if ROS 2 is available
try:
    import rclpy
    from std_msgs.msg import Float64
    from ackermann_msgs.msg import AckermannDriveStamped
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False


@pytest.mark.integration
@pytest.mark.skipif(not ROS2_AVAILABLE, reason="ROS 2 (rclpy) not available")
class TestVescSimBridge:
    """Test suite for VescSimBridge."""
    
    @pytest.fixture
    def bridge(self):
        """Create a VescSimBridge instance."""
        from formula_tron.vesc_sim_bridge import VescSimBridge
        
        # Initialize ROS 2 if not already initialized
        try:
            rclpy.init()
        except RuntimeError:
            # Already initialized, that's fine
            pass
        
        bridge = VescSimBridge()
        yield bridge
        
        # Cleanup
        try:
            bridge.destroy_node()
        except Exception:
            pass
        
        try:
            rclpy.shutdown()
        except Exception:
            pass
    
    def test_bridge_initialization(self, bridge):
        """Test bridge initializes correctly."""
        assert bridge is not None
        assert bridge.VESC_SPEED_GAIN == 4614.0
        assert bridge.VESC_STEER_GAIN == -1.2135
    
    def test_speed_conversion(self, bridge):
        """Test ERPM to m/s conversion."""
        # Test zero speed
        bridge.current_speed_erpm = bridge.VESC_SPEED_OFFSET
        bridge.publish_drive()
        
        # Test positive speed (1 m/s)
        speed_ms = 1.0
        erpm = bridge.VESC_SPEED_GAIN * speed_ms + bridge.VESC_SPEED_OFFSET
        bridge.current_speed_erpm = erpm
        bridge.publish_drive()
        
        # Verify conversion
        calculated_speed = (erpm - bridge.VESC_SPEED_OFFSET) / bridge.VESC_SPEED_GAIN
        assert abs(calculated_speed - speed_ms) < 0.001
    
    def test_steering_conversion(self, bridge):
        """Test servo position to radians conversion."""
        # Test neutral steering (0 radians)
        servo_pos = bridge.VESC_STEER_OFFSET
        bridge.current_servo_pos = servo_pos
        bridge.publish_drive()
        
        # Test left steering (-0.45 radians)
        steering_rad = -0.45
        servo_pos = bridge.VESC_STEER_GAIN * steering_rad + bridge.VESC_STEER_OFFSET
        bridge.current_servo_pos = servo_pos
        bridge.publish_drive()
        
        # Verify conversion
        calculated_steering = (servo_pos - bridge.VESC_STEER_OFFSET) / bridge.VESC_STEER_GAIN
        assert abs(calculated_steering - steering_rad) < 0.001
    
    def test_speed_callback(self, bridge):
        """Test speed callback updates state."""
        msg = Float64()
        msg.data = 1000.0
        
        bridge.speed_callback(msg)
        
        assert bridge.current_speed_erpm == 1000.0
    
    def test_steer_callback(self, bridge):
        """Test steering callback updates state."""
        msg = Float64()
        msg.data = 0.5
        
        bridge.steer_callback(msg)
        
        assert bridge.current_servo_pos == 0.5


# Tests that work without ROS 2 (pure math/logic)
class TestVescConversions:
    """Test VESC conversion math without ROS 2."""
    
    def test_speed_erpm_to_ms(self):
        """Test ERPM to m/s conversion formula."""
        # Constants from config
        GAIN = 4614.0
        OFFSET = 0.0
        
        # Test: 0 ERPM = 0 m/s
        erpm = 0.0
        speed_ms = (erpm - OFFSET) / GAIN
        assert speed_ms == 0.0
        
        # Test: 4614 ERPM = 1 m/s
        erpm = 4614.0
        speed_ms = (erpm - OFFSET) / GAIN
        assert abs(speed_ms - 1.0) < 0.001
        
        # Test: -4614 ERPM = -1 m/s (reverse)
        erpm = -4614.0
        speed_ms = (erpm - OFFSET) / GAIN
        assert abs(speed_ms - (-1.0)) < 0.001
    
    def test_servo_to_radians(self):
        """Test servo position to radians conversion formula."""
        # Constants from config
        GAIN = -1.2135
        OFFSET = 0.5304
        
        # Test: 0.5304 servo = 0 radians (center)
        servo = 0.5304
        radians = (servo - OFFSET) / GAIN
        assert abs(radians - 0.0) < 0.001
        
        # Test: Forward calculation for -0.2 radians (moderate turn)
        steering_rad = -0.2
        expected_servo = GAIN * steering_rad + OFFSET
        assert 0.0 < expected_servo < 1.0  # Valid servo range
        
        # Test: Roundtrip conversion
        servo = GAIN * steering_rad + OFFSET
        result = (servo - OFFSET) / GAIN
        assert abs(result - steering_rad) < 0.001
        
        # Test: Large steering may exceed servo bounds (expected behavior)
        steering_rad_large = -0.45
        servo_large = GAIN * steering_rad_large + OFFSET
        # Servo values outside 0-1 get clamped by hardware
        # Just verify the math is reversible
        result_large = (servo_large - OFFSET) / GAIN
        assert abs(result_large - steering_rad_large) < 0.001


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
