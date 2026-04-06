#!/usr/bin/env python3
"""
Unit tests for safety module.

Tests validation, watchdog timers, smoothing, and connection monitoring.
"""

import pytest
import numpy as np
import time
from formula_tron.utils.safety import (
    SafetyValidator,
    WatchdogTimer,
    ExponentialMovingAverage,
    ConnectionMonitor,
    safe_normalize
)


class TestSafetyValidator:
    """Test suite for SafetyValidator."""
    
    def test_validate_frame_valid(self):
        """Test validation of valid frames."""
        # Valid color frame
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        assert SafetyValidator.validate_frame(frame) is True
        
        # Valid grayscale frame
        frame_gray = np.zeros((480, 640), dtype=np.uint8)
        assert SafetyValidator.validate_frame(frame_gray) is True
    
    def test_validate_frame_invalid(self):
        """Test validation rejects invalid frames."""
        # None
        assert SafetyValidator.validate_frame(None) is False
        
        # Empty array
        empty = np.array([])
        assert SafetyValidator.validate_frame(empty) is False
        
        # Too small
        tiny = np.zeros((5, 5, 3), dtype=np.uint8)
        assert SafetyValidator.validate_frame(tiny) is False
        
        # Too large
        huge = np.zeros((20000, 20000, 3), dtype=np.uint8)
        assert SafetyValidator.validate_frame(huge) is False
    
    def test_validate_number_valid(self):
        """Test validation of valid numbers."""
        assert SafetyValidator.validate_number(5.0) is True
        assert SafetyValidator.validate_number(0) is True
        assert SafetyValidator.validate_number(-10.5) is True
        assert SafetyValidator.validate_number(100, min_val=0, max_val=200) is True
    
    def test_validate_number_invalid(self):
        """Test validation rejects invalid numbers."""
        # NaN
        assert SafetyValidator.validate_number(np.nan) is False
        
        # Inf
        assert SafetyValidator.validate_number(np.inf) is False
        assert SafetyValidator.validate_number(-np.inf) is False
        
        # Out of range
        assert SafetyValidator.validate_number(5, min_val=10) is False
        assert SafetyValidator.validate_number(5, max_val=3) is False
        
        # Wrong type
        assert SafetyValidator.validate_number("not a number") is False


class TestWatchdogTimer:
    """Test suite for WatchdogTimer."""
    
    def test_watchdog_initialization(self):
        """Test watchdog initializes correctly."""
        watchdog = WatchdogTimer(timeout=2.0, max_consecutive_errors=10)
        
        assert watchdog.timeout == 2.0
        assert watchdog.max_consecutive_errors == 10
        assert watchdog.should_stop() is False
    
    def test_watchdog_success_reset(self):
        """Test that success resets error count."""
        watchdog = WatchdogTimer(timeout=2.0, max_consecutive_errors=10)
        
        watchdog.on_error()
        watchdog.on_error()
        assert watchdog.consecutive_errors == 2
        
        watchdog.on_success()
        assert watchdog.consecutive_errors == 0
    
    def test_watchdog_timeout(self):
        """Test watchdog triggers on timeout."""
        watchdog = WatchdogTimer(timeout=0.1, max_consecutive_errors=100)
        
        # Wait longer than timeout (add small buffer for timing)
        time.sleep(0.2)
        
        assert watchdog.should_stop() is True
    
    def test_watchdog_max_errors(self):
        """Test watchdog triggers on max errors."""
        watchdog = WatchdogTimer(timeout=10.0, max_consecutive_errors=3)
        
        watchdog.on_error()
        watchdog.on_error()
        assert watchdog.should_stop() is False
        
        watchdog.on_error()
        assert watchdog.should_stop() is True
    
    def test_watchdog_reset(self):
        """Test watchdog reset functionality."""
        watchdog = WatchdogTimer(timeout=2.0, max_consecutive_errors=10)
        
        watchdog.on_error()
        watchdog.on_error()
        watchdog.reset()
        
        assert watchdog.consecutive_errors == 0
        assert watchdog.should_stop() is False


class TestExponentialMovingAverage:
    """Test suite for ExponentialMovingAverage."""
    
    def test_ema_initialization(self):
        """Test EMA initializes correctly."""
        ema = ExponentialMovingAverage(alpha=0.7)
        
        assert ema.alpha == 0.7
        assert ema.value is None
    
    def test_ema_first_update(self):
        """Test first update sets value directly."""
        ema = ExponentialMovingAverage(alpha=0.7)
        
        result = ema.update(10.0)
        
        assert result == 10.0
        assert ema.value == 10.0
    
    def test_ema_smoothing(self):
        """Test EMA smooths values correctly."""
        ema = ExponentialMovingAverage(alpha=0.5)  # 50% new, 50% old
        
        ema.update(10.0)  # First value
        result = ema.update(20.0)  # Second value
        
        # Should be average: 0.5 * 20 + 0.5 * 10 = 15
        assert result == 15.0
    
    def test_ema_max_jump(self):
        """Test EMA ignores jumps larger than max_jump."""
        ema = ExponentialMovingAverage(alpha=0.7, max_jump=5.0)
        
        ema.update(10.0)
        result = ema.update(100.0)  # Jump of 90, exceeds max_jump
        
        # Should ignore jump and keep old value
        assert result == 10.0
    
    def test_ema_reset(self):
        """Test EMA reset."""
        ema = ExponentialMovingAverage(alpha=0.7)
        
        ema.update(10.0)
        assert ema.value == 10.0
        
        ema.reset()
        assert ema.value is None
    
    def test_ema_get(self):
        """Test get without update."""
        ema = ExponentialMovingAverage(alpha=0.7)
        
        assert ema.get() is None
        
        ema.update(10.0)
        assert ema.get() == 10.0


class TestConnectionMonitor:
    """Test suite for ConnectionMonitor."""
    
    def test_monitor_initialization(self):
        """Test monitor initializes correctly."""
        monitor = ConnectionMonitor(timeout=1.0)
        
        assert monitor.timeout == 1.0
        assert monitor.connected is False
    
    def test_monitor_on_frame(self):
        """Test frame arrival updates connection."""
        monitor = ConnectionMonitor(timeout=1.0)
        
        gap = monitor.on_frame()
        
        assert gap is None  # First frame has no gap
        assert monitor.connected is True
        assert monitor.frame_count == 1
    
    def test_monitor_frame_gap(self):
        """Test frame gap calculation."""
        monitor = ConnectionMonitor(timeout=1.0)
        
        monitor.on_frame()
        time.sleep(0.1)
        gap = monitor.on_frame()
        
        assert gap is not None
        assert gap >= 0.1
    
    def test_monitor_is_connected(self):
        """Test connection status check."""
        monitor = ConnectionMonitor(timeout=0.1)
        
        assert monitor.is_connected() is False
        
        monitor.on_frame()
        assert monitor.is_connected() is True
        
        # Wait longer than timeout (add buffer for timing)
        time.sleep(0.2)
        assert monitor.is_connected() is False


class TestSafeNormalize:
    """Test suite for safe_normalize function."""
    
    def test_normalize_center(self):
        """Test normalization at center."""
        result = safe_normalize(320.0, 320.0, 320.0)
        
        assert result == 0.0
    
    def test_normalize_left(self):
        """Test normalization to the left."""
        result = safe_normalize(0.0, 320.0, 320.0)
        
        assert result == -1.0
    
    def test_normalize_right(self):
        """Test normalization to the right."""
        result = safe_normalize(640.0, 320.0, 320.0)
        
        assert result == 1.0
    
    def test_normalize_clamping(self):
        """Test normalization clamps to [-1, 1]."""
        # Way beyond range
        result = safe_normalize(10000.0, 320.0, 320.0)
        
        assert result == 1.0
    
    def test_normalize_nan_input(self):
        """Test normalization handles NaN."""
        result = safe_normalize(np.nan, 320.0, 320.0)
        
        assert result == 0.0
    
    def test_normalize_inf_input(self):
        """Test normalization handles Inf."""
        result = safe_normalize(np.inf, 320.0, 320.0)
        
        assert result == 0.0
    
    def test_normalize_small_range(self):
        """Test normalization with very small range."""
        result = safe_normalize(10.0, 5.0, 0.1)  # Range too small
        
        # Should use default range of 1.0
        assert abs(result) <= 1.0


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
