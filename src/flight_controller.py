"""Deterministic-loop PID Flight Controller & Failsafe State Machine."""

from dataclasses import dataclass
from enum import Enum
from typing import Tuple


class FlightState(Enum):
    IDLE = "IDLE"
    TRACKING = "TRACKING"
    LANDING = "LANDING"
    FAILSAFE = "FAILSAFE"


@dataclass
class ControlCommand:
    vx: float
    vy: float
    state: FlightState


class PIDAxis:
    """Single-axis PID controller with anti-windup clamping."""

    def __init__(self, kp: float, ki: float, kd: float, max_out: float = 2.0) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self._integral = 0.0
        self._prev_error = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0
        self._integral = max(-self.max_out, min(self.max_out, self._integral + error * dt))
        derivative = (error - self._prev_error) / dt
        self._prev_error = error
        output = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(-self.max_out, min(self.max_out, output))


class UAVFlightController:
    """Closed-loop UAV controller with watchdog failsafe."""

    def __init__(self, watchdog_limit: int = 5) -> None:
        self.pid_x = PIDAxis(kp=4.0, ki=0.2, kd=0.5, max_out=3.0)
        self.pid_y = PIDAxis(kp=4.0, ki=0.2, kd=0.5, max_out=3.0)
        self.state = FlightState.IDLE
        self.watchdog_limit = watchdog_limit
        self._missed_frames = 0

    def step(
        self,
        detected: bool,
        offset_x: float,
        offset_y: float,
        dt: float,
    ) -> ControlCommand:
        if not detected:
            self._missed_frames += 1
            if self._missed_frames >= self.watchdog_limit:
                self.state = FlightState.FAILSAFE
                self.pid_x.reset()
                self.pid_y.reset()
                return ControlCommand(vx=0.0, vy=0.0, state=self.state)
            return ControlCommand(vx=0.0, vy=0.0, state=self.state)

        self._missed_frames = 0
        if abs(offset_x) < 0.02 and abs(offset_y) < 0.02:
            self.state = FlightState.LANDING
        else:
            self.state = FlightState.TRACKING

        vx = self.pid_x.update(offset_x, dt)
        vy = self.pid_y.update(offset_y, dt)
        return ControlCommand(vx=vx, vy=vy, state=self.state)
