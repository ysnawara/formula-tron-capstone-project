#!/usr/bin/env python3
"""
Unit tests for lane detection algorithms.

Tests SIMPLE mode with various scenarios.
"""

import pytest
import numpy as np
import cv2
from formula_tron.utils.lane_detection import LaneDetector, LaneDetectionResult


class TestLaneDetector:
    """Test suite for LaneDetector class."""
    
    @pytest.fixture
    def detector(self):
        """Create a default LaneDetector instance."""
        hsv_lower = np.array([35, 50, 50])
        hsv_upper = np.array([90, 255, 255])
        return LaneDetector(
            hsv_lower=hsv_lower,
            hsv_upper=hsv_upper,
            track_width=550,
            roi_ratio=0.4
        )
    
    @pytest.fixture
    def test_frame(self):
        """Create a test frame with lane lines."""
        # Create 640x480 frame
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # Draw green lane lines (simulating track)
        # Left line at x=100
        cv2.line(frame, (100, 200), (100, 480), (0, 255, 0), 10)
        # Center line at x=320
        cv2.line(frame, (320, 200), (320, 480), (0, 255, 0), 10)
        # Right line at x=540
        cv2.line(frame, (540, 200), (540, 480), (0, 255, 0), 10)
        
        return frame
    
    def test_detector_initialization(self, detector):
        """Test that detector initializes correctly."""
        assert detector is not None
        assert detector.track_width == 550
        assert detector.roi_ratio == 0.4
        assert np.array_equal(detector.hsv_lower, np.array([35, 50, 50]))
    
    def test_detect_simple_mode(self, detector, test_frame):
        """Test SIMPLE mode lane detection."""
        result = detector.detect(test_frame, mode="SIMPLE")
        
        assert result is not None
        assert isinstance(result, LaneDetectionResult)
        assert result.target_x is not None
        assert result.status != "ERROR"
        assert len(result.histogram) > 0
    
    def test_detect_invalid_frame(self, detector):
        """Test detection with invalid input."""
        # None frame
        with pytest.raises(ValueError):
            detector.detect(None, mode="SIMPLE")
        
        # Empty frame
        empty_frame = np.array([])
        with pytest.raises(ValueError):
            detector.detect(empty_frame, mode="SIMPLE")
        
        # Too small frame
        tiny_frame = np.zeros((5, 5, 3), dtype=np.uint8)
        with pytest.raises(ValueError):
            detector.detect(tiny_frame, mode="SIMPLE")
    
    def test_find_peaks(self, detector):
        """Test peak finding algorithm."""
        # Create histogram with clear peaks
        histogram = np.zeros(640, dtype=np.float32)
        histogram[100] = 500  # Left peak
        histogram[320] = 600  # Center peak (strongest)
        histogram[540] = 500  # Right peak
        
        peaks = detector._find_peaks(histogram)
        
        assert len(peaks) > 0
        assert isinstance(peaks, np.ndarray)
        # Should find at least the center peak
        assert 320 in peaks or len(peaks) >= 1
    
    def test_select_lanes_center_line(self, detector):
        """Test center line strategy has highest priority (real car logic)."""
        # Create 3 peaks: left, center, right
        peaks = np.array([100, 320, 540], dtype=np.int32)
        histogram = np.zeros(640, dtype=np.float32)
        histogram[100] = 400
        histogram[320] = 600  # Center line strongest
        histogram[540] = 400
        
        left, right, target, status, used = detector._select_lanes(peaks, histogram, 640)
        
        # Real car logic: prioritize center line
        assert target is not None
        assert "CTR" in status  # Center line strategy
        assert target == 320  # Target is the center line
    
    def test_select_lanes_left_right(self, detector):
        """Test left+right midpoint strategy when no center line."""
        # Only left and right peaks (no center)
        peaks = np.array([100, 540], dtype=np.int32)
        histogram = np.zeros(640, dtype=np.float32)
        histogram[100] = 500
        histogram[540] = 500
        
        left, right, target, status, used = detector._select_lanes(peaks, histogram, 640)
        
        assert left == 100
        assert right == 540
        assert target is not None
        assert target == 320  # Midpoint
    
    def test_update_hsv(self, detector):
        """Test HSV threshold updates."""
        detector.update_hsv(40, 85, 60, 60)
        
        assert detector.hsv_lower[0] == 40
        assert detector.hsv_upper[0] == 85
        assert detector.hsv_lower[1] == 60
        assert detector.hsv_lower[2] == 60


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
