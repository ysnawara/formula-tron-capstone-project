#!/usr/bin/env python3
"""
Lane Detection - Finds where the lane lines are in a camera image.
Uses histogram peak finding (Classic SIMPLE mode).
"""

import cv2
import numpy as np
import scipy.signal
from typing import Optional, Tuple, List
from dataclasses import dataclass


@dataclass
class LaneDetectionResult:
    """Result from lane detection."""
    target_x: Optional[float]   # X position to aim for (pixels, in original image space)
    left_peak: Optional[int]    # Left lane line position
    right_peak: Optional[int]   # Right lane line position
    mask: np.ndarray            # Binary mask of detected pixels
    histogram: np.ndarray       # Column sums
    all_peaks: np.ndarray       # ALL detected peaks (for visualization)
    used_peaks: np.ndarray      # Peaks used in strategy (for visualization)
    status: str                 # Status message


class LaneDetector:
    """Detects lane lines using color filtering and histogram peaks."""

    def __init__(
        self,
        hsv_lower: np.ndarray = None,
        hsv_upper: np.ndarray = None,
        track_width: int = 550,
        roi_ratio: float = 0.4,
    ):
        self.hsv_lower = hsv_lower if hsv_lower is not None else np.array([35, 50, 50])
        self.hsv_upper = hsv_upper if hsv_upper is not None else np.array([90, 255, 255])
        self.track_width = track_width
        self.roi_ratio = roi_ratio
        self.min_valid_width = int(track_width * 0.6)
        
        # State memory for hysteresis (prevents stuttering)
        self.last_strategy = "NONE"
        self.strategy_lock_counter = 0
        self.LOCK_FRAMES = 5  # Stick to a strategy for at least 5 frames

    def detect(self, frame: np.ndarray, mode: str = "SIMPLE") -> LaneDetectionResult:
        """
        Detect lane lines in a camera frame.
        Only SIMPLE mode is supported (mode parameter ignored).
        """
        if frame is None or frame.size == 0 or len(frame.shape) < 2:
            raise ValueError("Invalid frame")

        h, w = frame.shape[:2]
        if h < 10 or w < 10:
            raise ValueError("Frame too small")

        try:
            # 1. Color Filtering
            # Extract ROI
            roi_h = max(int(h * self.roi_ratio), 10)
            roi = frame[h - roi_h:h, :]
            
            # Convert to HSV
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
            
            # Morphological Cleanup
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.erode(mask, kernel, iterations=1)
            mask = cv2.dilate(mask, kernel, iterations=2)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # 2. Use SIMPLE mode (only mode supported)
            return self._detect_simple(mask, h, w, roi_h)

        except Exception as e:
            # Safe fallback
            safe_mask = np.zeros((h // 4, w), dtype=np.uint8)
            safe_hist = np.zeros(w, dtype=np.float32)
            return LaneDetectionResult(
                None, None, None, safe_mask, safe_hist, 
                np.array([]), np.array([]), f"ERROR: {str(e)}"
            )

    def _detect_simple(self, mask: np.ndarray, h: int, w: int, roi_h: int) -> LaneDetectionResult:
        """Classic Histogram Peak Finding."""
        # Sum columns
        histogram = np.sum(mask, axis=0).astype(np.float32)
        if len(histogram) > 10:
            histogram = cv2.GaussianBlur(histogram.reshape(1, -1), (1, 15), 0).flatten()

        # Find peaks
        all_peaks = self._find_peaks(histogram)

        # Select best lane pair
        left, right, target_x, status, used = self._select_lanes(all_peaks, histogram, w)

        return LaneDetectionResult(
            target_x=target_x,
            left_peak=left,
            right_peak=right,
            mask=mask,
            histogram=histogram,
            all_peaks=all_peaks,
            used_peaks=used,
            status=status
        )

    def _find_peaks(self, histogram: np.ndarray) -> np.ndarray:
        """Find significant peaks in histogram."""
        hist_max = float(np.max(histogram)) if len(histogram) > 0 else 0.0
        if hist_max == 0:
            return np.array([], dtype=np.int32)

        peaks, _ = scipy.signal.find_peaks(
            histogram,
            height=max(hist_max * 0.15, 200),
            distance=max(int(self.track_width * 0.3), 10),
            prominence=max(hist_max * 0.1, 50),
        )
        return peaks

    def _select_lanes(self, peaks, histogram, width):
        """Pick the best lanes using stability-weighted fusion."""
        center_x = width // 2

        if len(peaks) == 0:
            self.last_strategy = "NONE"
            return None, None, None, "NO LINES", np.array([])

        # Filter peaks (must be significant)
        heights = histogram[peaks]
        # Sort by height (strongest first)
        strong_idxs = np.argsort(heights)[::-1]
        strong = peaks[strong_idxs]
        
        # Categorize peaks by position
        left_candidates = []
        center_candidates = []
        right_candidates = []
        
        # Define regions (Left | Center | Right)
        left_zone = width * 0.35
        right_zone = width * 0.65
        
        for p in strong:
            if p < left_zone:
                left_candidates.append(p)
            elif p > right_zone:
                right_candidates.append(p)
            else:
                center_candidates.append(p)
        
        # Candidates
        left = left_candidates[0] if left_candidates else None
        center = center_candidates[0] if center_candidates else None
        right = right_candidates[0] if right_candidates else None
        
        # Strategies: (Target, UsedPeaks, StrategyName, Score)
        strategies = []
        
        # 1. Center Line (Best)
        if center is not None:
            score = 2.0
            # Boost score if we were using it recently (Sticky logic)
            if "CTR" in self.last_strategy: score += 0.5
            strategies.append((center, [center], "CTR", score))
            
        # 2. Left + Right (Good)
        if left is not None and right is not None:
            # Check width validity
            lane_width = right - left
            width_error = abs(lane_width - self.track_width)
            if width_error < self.track_width * 0.3: # Within 30% of expected
                score = 1.5
                if "L+R" in self.last_strategy: score += 0.5
                midpoint = (left + right) / 2.0
                strategies.append((midpoint, [left, right], "L+R", score))
            
        # 3. Left Only (Fallback)
        if left is not None:
            score = 1.0
            if "L_ONLY" in self.last_strategy: score += 0.5
            target = left + (self.track_width / 2.0)
            strategies.append((target, [left], "L_ONLY", score))
            
        # 4. Right Only (Fallback)
        if right is not None:
            score = 1.0
            if "R_ONLY" in self.last_strategy: score += 0.5
            target = right - (self.track_width / 2.0)
            strategies.append((target, [right], "R_ONLY", score))
            
        # Select best strategy
        if not strategies:
            return None, None, None, "LOST", np.array([])
            
        # Sort by score descending
        strategies.sort(key=lambda x: x[3], reverse=True)
        best_target, best_peaks, best_name, _ = strategies[0]
        
        # Update memory
        self.last_strategy = best_name
        
        # Determine which peaks to return based on strategy
        return_left = None
        return_right = None
        if best_name == "L+R":
            return_left = left
            return_right = right
        elif best_name == "L_ONLY":
            return_left = left
        elif best_name == "R_ONLY":
            return_right = right
        # CTR doesn't return left/right peaks
        
        return (
            return_left,
            return_right,
            best_target, 
            f"FUSION: {best_name}", 
            np.unique(np.array(best_peaks))
        )

    def update_hsv(self, h_min, h_max, s_min, v_min):
        """Update color thresholds."""
        self.hsv_lower = np.array([h_min, s_min, v_min])
        self.hsv_upper = np.array([h_max, 255, 255])

    def update_track_width(self, width):
        """Update expected track width."""
        self.track_width = width
        self.min_valid_width = int(width * 0.6)
