from __future__ import annotations

import math
import time
from collections.abc import Sequence

from .profile import VehicleProfile
from .types import ControlCommand, Obstacle, VehicleState


class SafetySupervisor:
    """Final authority: malformed, stale or hazardous input becomes braking."""

    def __init__(self, profile: VehicleProfile) -> None:
        self.profile = profile

    def apply(
        self,
        state: VehicleState,
        requested: ControlCommand,
        obstacles: Sequence[Obstacle] = (),
        now_s: float | None = None,
    ) -> ControlCommand:
        now_s = time.monotonic() if now_s is None else now_s
        if not state.is_finite():
            return ControlCommand.stopped("invalid vehicle state", emergency=True)
        if now_s - state.timestamp_s > self.profile.control_timeout_s:
            return ControlCommand.stopped("stale vehicle state", emergency=True)
        if requested.emergency_stop:
            return ControlCommand.stopped(requested.reason or "requested emergency stop", emergency=True)
        command_values = (requested.throttle, requested.brake, requested.steering)
        if not all(math.isfinite(value) for value in command_values):
            return ControlCommand.stopped("invalid control command", emergency=True)

        if self._obstacle_requires_stop(state, obstacles):
            return ControlCommand.stopped("obstacle inside stopping envelope", emergency=True)

        return ControlCommand(
            throttle=max(0.0, min(1.0, requested.throttle)),
            brake=max(0.0, min(1.0, requested.brake)),
            steering=max(-1.0, min(1.0, requested.steering)),
            reverse=requested.reverse,
            reason=requested.reason,
        )

    def _obstacle_requires_stop(self, state: VehicleState, obstacles: Sequence[Obstacle]) -> bool:
        speed = max(0.0, state.speed_mps)
        stopping_distance = (
            speed * self.profile.control_timeout_s
            + speed * speed / (2.0 * self.profile.max_service_deceleration_mps2)
            + self.profile.minimum_obstacle_margin_m
        )
        half_width = self.profile.width_m / 2.0
        cos_yaw, sin_yaw = math.cos(state.pose.yaw_rad), math.sin(state.pose.yaw_rad)
        for obstacle in obstacles:
            dx, dy = obstacle.x_m - state.pose.x_m, obstacle.y_m - state.pose.y_m
            longitudinal = dx * cos_yaw + dy * sin_yaw
            lateral = -dx * sin_yaw + dy * cos_yaw
            if 0 <= longitudinal - obstacle.radius_m <= stopping_distance:
                if abs(lateral) <= half_width + obstacle.radius_m:
                    return True
        return False
