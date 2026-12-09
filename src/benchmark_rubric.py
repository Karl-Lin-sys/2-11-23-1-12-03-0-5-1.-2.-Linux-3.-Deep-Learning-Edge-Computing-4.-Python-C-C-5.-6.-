"""Objective 15-Minute Interview Benchmark & Telemetry Scorecard."""

import json
import math
from typing import Dict, Any, List

from src.edge_vision import EdgeTargetDetector
from src.flight_controller import FlightState, UAVFlightController


def run_benchmark(steps: int = 120, dt: float = 0.05) -> Dict[str, Any]:
    detector = EdgeTargetDetector(confidence_threshold=0.65)
    controller = UAVFlightController(watchdog_limit=5)

    uav_x, uav_y = 0.0, 0.0
    target_x, target_y = 6.0, -4.0

    latencies_ms: List[float] = []
    errors: List[float] = []

    for _ in range(steps):
        det = detector.detect((uav_x, uav_y), (target_x, target_y))
        latencies_ms.append(det.inference_ms)
        cmd = controller.step(det.detected, det.offset_x, det.offset_y, dt)
        uav_x += cmd.vx * dt
        uav_y += cmd.vy * dt
        errors.append(math.hypot(target_x - uav_x, target_y - uav_y))

    latencies_ms.sort()
    p95_idx = min(len(latencies_ms) - 1, int(0.95 * len(latencies_ms)))
    p95_latency_ms = latencies_ms[p95_idx]
    final_error = errors[-1]

    # Verify failsafe triggers on consecutive frame dropouts
    for _ in range(5):
        det_drop = detector.detect((uav_x, uav_y), (target_x, target_y), frame_dropout=True)
        cmd_drop = controller.step(det_drop.detected, det_drop.offset_x, det_drop.offset_y, dt)

    passed = (
        p95_latency_ms < 10.0
        and final_error < 0.25
        and cmd_drop.state == FlightState.FAILSAFE
    )

    return {
        "p95_inference_ms": round(p95_latency_ms, 4),
        "final_tracking_error_m": round(final_error, 4),
        "failsafe_verified": cmd_drop.state == FlightState.FAILSAFE,
        "overall_pass": passed,
    }


if __name__ == "__main__":
    report = run_benchmark()
    print(json.dumps(report, indent=2))
