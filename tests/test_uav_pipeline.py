import unittest

from src.benchmark_rubric import run_benchmark
from src.edge_vision import EdgeTargetDetector
from src.flight_controller import FlightState, UAVFlightController


class TestUAVPipeline(unittest.TestCase):
    def test_detector_tracks_target(self) -> None:
        detector = EdgeTargetDetector()
        res = detector.detect((0.0, 0.0), (5.0, -5.0))
        self.assertTrue(res.detected)
        self.assertGreater(res.offset_x, 0.0)
        self.assertLess(res.offset_y, 0.0)

    def test_failsafe_on_dropout(self) -> None:
        ctrl = UAVFlightController(watchdog_limit=3)
        for _ in range(3):
            cmd = ctrl.step(False, 0.0, 0.0, 0.05)
        self.assertEqual(cmd.state, FlightState.FAILSAFE)
        self.assertEqual(cmd.vx, 0.0)
        self.assertEqual(cmd.vy, 0.0)

    def test_closed_loop_benchmark_passes(self) -> None:
        report = run_benchmark()
        self.assertTrue(report["overall_pass"])
        self.assertTrue(report["failsafe_verified"])
        self.assertLess(report["final_tracking_error_m"], 0.25)


if __name__ == "__main__":
    unittest.main()
