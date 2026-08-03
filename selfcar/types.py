from __future__ import annotations

from dataclasses import dataclass, field
import math
import time


@dataclass(frozen=True)
class Pose2D:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class VehicleState:
    pose: Pose2D = field(default_factory=Pose2D)
    speed_mps: float = 0.0
    timestamp_s: float = field(default_factory=time.monotonic)

    def is_finite(self) -> bool:
        values = (self.pose.x_m, self.pose.y_m, self.pose.yaw_rad, self.speed_mps)
        return all(math.isfinite(value) for value in values)


@dataclass(frozen=True)
class ControlCommand:
    throttle: float = 0.0
    brake: float = 0.0
    steering: float = 0.0
    reverse: bool = False
    emergency_stop: bool = False
    reason: str = ""

    @classmethod
    def stopped(cls, reason: str, emergency: bool = False) -> "ControlCommand":
        return cls(brake=1.0, emergency_stop=emergency, reason=reason)


@dataclass(frozen=True)
class Waypoint:
    x_m: float
    y_m: float
    target_speed_mps: float


@dataclass(frozen=True)
class Obstacle:
    x_m: float
    y_m: float
    radius_m: float = 0.5
