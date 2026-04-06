#!/usr/bin/env python3
"""
Safety Module - Keeps the car from crashing due to software errors.
"""

import numpy as np
from typing import Optional, Tuple, Any
import time


class SafetyValidator:
    """Checks inputs to make sure they're safe."""

    @staticmethod
    def validate_frame(frame: Any) -> bool:
        """Check if the camera frame is valid.
        
        Args:
            frame: Input frame (numpy array or similar)
            
        Returns:
            bool: True if frame is valid, False otherwise
        """
        if frame is None:
            return False
        if not hasattr(frame, 'size') or frame.size == 0:
            return False
        if not hasattr(frame, 'shape') or len(frame.shape) < 2:
            return False
        h, w = frame.shape[:2]
        # Reasonable bounds: minimum 10x10, maximum 10000x10000
        if h < 10 or w < 10 or h > 10000 or w > 10000:
            return False
        # Check for valid dtype (should be numeric)
        if hasattr(frame, 'dtype'):
            if not np.issubdtype(frame.dtype, np.number):
                return False
        return True

    @staticmethod
    def validate_number(value: Any, min_val: float = None, max_val: float = None) -> bool:
        """Check if number is valid (not NaN/inf, in range).
        
        Args:
            value: Value to validate
            min_val: Minimum allowed value (optional)
            max_val: Maximum allowed value (optional)
            
        Returns:
            bool: True if value is valid, False otherwise
        """
        if not isinstance(value, (int, float, np.number)):
            return False
        # Convert to float for NaN/inf checks
        try:
            val_float = float(value)
        except (ValueError, TypeError):
            return False
        if np.isnan(val_float) or np.isinf(val_float):
            return False
        if min_val is not None and val_float < min_val:
            return False
        if max_val is not None and val_float > max_val:
            return False
        return True


class WatchdogTimer:
    """Stops the car if vision stops working."""

    def __init__(self, timeout: float = 2.0, max_consecutive_errors: int = 10):
        self.timeout = timeout
        self.max_consecutive_errors = max_consecutive_errors
        self.last_success_time = time.time()
        self.consecutive_errors = 0
        self.stopped = False

    def on_success(self):
        """Call when a frame works."""
        self.last_success_time = time.time()
        self.consecutive_errors = 0

    def on_error(self):
        """Call when a frame fails."""
        self.consecutive_errors += 1

    def should_stop(self) -> bool:
        """Returns True if car should stop."""
        if self.stopped:
            return True
        if (time.time() - self.last_success_time) > self.timeout:
            self.stopped = True
            return True
        if self.consecutive_errors >= self.max_consecutive_errors:
            self.stopped = True
            return True
        return False

    def reset(self):
        """Reset when autonomous mode restarts."""
        self.last_success_time = time.time()
        self.consecutive_errors = 0
        self.stopped = False


class ExponentialMovingAverage:
    """Smooths out noisy values."""

    def __init__(self, alpha: float = 0.7, max_jump: Optional[float] = None):
        self.alpha = alpha
        self.max_jump = max_jump
        self.value = None

    def update(self, new_value: float) -> float:
        """Add new value and return smoothed result."""
        if self.value is None:
            self.value = new_value
            return new_value
        if self.max_jump is not None and abs(new_value - self.value) > self.max_jump:
            return self.value  # Ignore glitch
        self.value = self.alpha * new_value + (1.0 - self.alpha) * self.value
        return self.value

    def reset(self):
        """Reset filter."""
        self.value = None

    def get(self) -> Optional[float]:
        """Get current value without updating."""
        return self.value
    
    def set_alpha(self, alpha: float):
        """Update smoothing factor (0.0-1.0)."""
        self.alpha = max(0.0, min(1.0, alpha))


class ConnectionMonitor:
    """Checks if camera is connected."""

    def __init__(self, timeout: float = 1.0, frame_drop_threshold: float = 0.2):
        self.timeout = timeout
        self.frame_drop_threshold = frame_drop_threshold
        self.last_frame_time = time.time()
        self.frame_count = 0
        self.connected = False

    def on_frame(self) -> Optional[float]:
        """Call when frame arrives. Returns time gap if frame was dropped."""
        now = time.time()
        gap = None
        if self.frame_count > 0:
            gap = now - self.last_frame_time
        self.last_frame_time = now
        self.frame_count += 1
        self.connected = True
        return gap

    def is_connected(self) -> bool:
        """Check if camera is connected."""
        if not self.connected:
            return False
        return (time.time() - self.last_frame_time) < self.timeout


def safe_normalize(value: float, center: float, half_range: float) -> float:
    """Normalize value to [-1, 1] range.
    
    Args:
        value: Value to normalize
        center: Center point
        half_range: Half of the range
        
    Returns:
        float: Normalized value in [-1, 1], or 0.0 on error
    """
    try:
        # Validate inputs
        if np.isnan(value) or np.isinf(value):
            return 0.0
        if np.isnan(center) or np.isinf(center):
            return 0.0
        if np.isnan(half_range) or np.isinf(half_range) or half_range < 1.0:
            half_range = 1.0  # Safe default
        
        normalized = (value - center) / half_range
        
        # Check for invalid result
        if np.isnan(normalized) or np.isinf(normalized):
            return 0.0
        
        # Clamp to [-1, 1]
        return max(-1.0, min(1.0, normalized))
    except Exception:
        return 0.0
