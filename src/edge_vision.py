"""Lightweight Edge-Computing Computer Vision Target Detector."""

from dataclasses import dataclass
import time
from typing import Optional, Tuple


@dataclass
class DetectionResult:
    """Result of a single-frame edge vision inference."""

    detected: bool
    offset_x: float  # Normalized [-1.0, 1.0] horizontal error from frame center
    offset_y: float  # Normalized [-1.0, 1.0] vertical error from frame center
    confidence: float
    inference_ms: float


class EdgeTargetDetector:
    """Simulates a lightweight quantized CV/DL detector on an edge device."""

    def __init__(self, confidence_threshold: float = 0.65) -> None:
        self.confidence_threshold = confidence_threshold

    def detect(
        self,
        uav_pos: Tuple[float, float],
        target_pos: Tuple[float, float],
        frame_dropout: bool = False,
    ) -> DetectionResult:
        """Estimate normalized target offset from UAV camera frame."""
        t0 = time.perf_counter()

        if frame_dropout:
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return DetectionResult(
                detected=False,
                offset_x=0.0,
                offset_y=0.0,
                confidence=0.0,
                inference_ms=elapsed_ms,
            )

        dx = target_pos[0] - uav_pos[0]
        dy = target_pos[1] - uav_pos[1]

        # Clamp normalized camera-frame offset to [-1.0, 1.0]
        offset_x = max(-1.0, min(1.0, dx / 10.0))
        offset_y = max(-1.0, min(1.0, dy / 10.0))

        # Confidence degrades slightly at extreme edges
        edge_dist = (offset_x ** 2 + offset_y ** 2) ** 0.5
        confidence = max(0.0, min(1.0, 0.98 - 0.15 * edge_dist))
        detected = confidence >= self.confidence_threshold

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return DetectionResult(
            detected=detected,
            offset_x=offset_x,
            offset_y=offset_y,
            confidence=confidence,
            inference_ms=elapsed_ms,
        )
