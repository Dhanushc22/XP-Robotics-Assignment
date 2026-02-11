"""
perception.py
─────────────
Purpose:
  Object detection using OpenCV — equivalent to ROS 2 perception_node.py.

  Pipeline:
    1. Receive BGR image (from PyBullet camera or file)
    2. Convert BGR → HSV
    3. Apply dual-range red mask
    4. Find contours → largest = detected cube
    5. Estimate 3D pose via pinhole camera model
    6. Return detection result

  This module is framework-agnostic — same logic works in ROS 2 or standalone.
"""

import cv2
import numpy as np
from dataclasses import dataclass
from typing import Optional, Tuple
from config import Config


@dataclass
class DetectionResult:
    """Result of a single object detection."""
    detected: bool
    pixel_centroid: Optional[Tuple[float, float]] = None
    position_3d: Optional[np.ndarray] = None
    contour: Optional[np.ndarray] = None
    mask: Optional[np.ndarray] = None
    confidence: float = 0.0
    depth_estimate: float = 0.0
    debug_image: Optional[np.ndarray] = None


class ObjectPerception:
    """
    Red cube detector using HSV color segmentation.
    Equivalent to the ROS 2 perception_node.
    """

    def __init__(self, config: Config = None):
        self.cfg = config or Config()

        self._hsv_lower_1 = np.array(self.cfg.perception.hsv_lower_1, dtype=np.uint8)
        self._hsv_upper_1 = np.array(self.cfg.perception.hsv_upper_1, dtype=np.uint8)
        self._hsv_lower_2 = np.array(self.cfg.perception.hsv_lower_2, dtype=np.uint8)
        self._hsv_upper_2 = np.array(self.cfg.perception.hsv_upper_2, dtype=np.uint8)

        self._detection_count = 0
        print("[Perception] ObjectPerception initialized")

    def detect(self, image: np.ndarray) -> DetectionResult:
        """
        Detect the red cube in the given BGR image.

        Args:
            image: BGR image (numpy array, HxWx3)

        Returns:
            DetectionResult with detection info
        """
        if image is None or image.size == 0:
            return DetectionResult(detected=False)

        # 1. BGR → HSV
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # 2. Dual-range red mask (hue wraps around 0/180)
        mask1 = cv2.inRange(hsv, self._hsv_lower_1, self._hsv_upper_1)
        mask2 = cv2.inRange(hsv, self._hsv_lower_2, self._hsv_upper_2)
        mask = cv2.bitwise_or(mask1, mask2)

        # 3. Morphological cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        # 4. Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return DetectionResult(detected=False, mask=mask)

        # 5. Filter by area & select largest
        valid = [c for c in contours if cv2.contourArea(c) >= self.cfg.perception.min_contour_area]
        if not valid:
            return DetectionResult(detected=False, mask=mask)

        largest = max(valid, key=cv2.contourArea)
        area = cv2.contourArea(largest)

        # 6. Compute centroid
        moments = cv2.moments(largest)
        if moments["m00"] == 0:
            return DetectionResult(detected=False, mask=mask)

        cx = moments["m10"] / moments["m00"]
        cy = moments["m01"] / moments["m00"]

        # 7. Estimate depth from apparent size
        depth = self._estimate_depth(largest)

        # 8. Project to 3D (camera optical frame)
        pos_3d = self._pixel_to_3d((cx, cy), depth)

        # 9. Confidence based on contour area relative to expected
        expected_area = (self.cfg.perception.object_real_size * self.cfg.camera.fx / depth) ** 2
        confidence = min(area / max(expected_area, 1), 1.0)

        # 10. Draw debug image
        debug = self._draw_debug(image, (cx, cy), largest, pos_3d, confidence)

        self._detection_count += 1

        return DetectionResult(
            detected=True,
            pixel_centroid=(cx, cy),
            position_3d=pos_3d,
            contour=largest,
            mask=mask,
            confidence=confidence,
            depth_estimate=depth,
            debug_image=debug,
        )

    def _estimate_depth(self, contour: np.ndarray) -> float:
        """Estimate depth using apparent size and pinhole model."""
        try:
            _, (w, h), _ = cv2.minAreaRect(contour)
            pixel_size = max(w, h)

            if pixel_size < 5:
                return 0.5  # Fallback

            depth = (self.cfg.perception.object_real_size * self.cfg.camera.fx) / pixel_size

            if 0.05 < depth < 2.0:
                return depth
        except Exception:
            pass

        return 0.5

    def _pixel_to_3d(
        self, centroid: Tuple[float, float], depth: float
    ) -> np.ndarray:
        """Convert pixel + depth → 3D position in camera optical frame."""
        u, v = centroid
        x = (u - self.cfg.camera.cx) * depth / self.cfg.camera.fx
        y = (v - self.cfg.camera.cy) * depth / self.cfg.camera.fy
        z = depth
        return np.array([x, y, z])

    def _draw_debug(
        self,
        image: np.ndarray,
        centroid: Tuple[float, float],
        contour: np.ndarray,
        pos_3d: np.ndarray,
        confidence: float,
    ) -> np.ndarray:
        """Create annotated debug visualization."""
        debug = image.copy()

        # Contour
        cv2.drawContours(debug, [contour], -1, (0, 255, 0), 2)

        # Centroid
        cx, cy = int(centroid[0]), int(centroid[1])
        cv2.circle(debug, (cx, cy), 6, (0, 0, 255), -1)
        cv2.circle(debug, (cx, cy), 12, (0, 255, 255), 2)

        # Crosshair
        cv2.line(debug, (cx - 15, cy), (cx + 15, cy), (0, 255, 255), 1)
        cv2.line(debug, (cx, cy - 15), (cx, cy + 15), (0, 255, 255), 1)

        # Label
        label = f"Cube ({pos_3d[0]:.2f}, {pos_3d[1]:.2f}, {pos_3d[2]:.2f})m"
        cv2.putText(debug, label, (cx + 15, cy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)

        conf_label = f"Conf: {confidence:.0%}"
        cv2.putText(debug, conf_label, (cx + 15, cy + 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)

        # Header
        cv2.putText(debug, "PERCEPTION: Red Cube Detection", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        return debug
