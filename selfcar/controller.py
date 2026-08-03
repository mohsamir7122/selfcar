from __future__ import annotations

import math
from collections.abc import Sequence

from .profile import VehicleProfile
from .types import ControlCommand, VehicleState, Waypoint


class WaypointFollower:
    def __init__(self, profile: VehicleProfile, arrival_radius_m: float = 0.8) -> None:
        self.profile = profile
        self.arrival_radius_m = arrival_radius_m
        self._index = 0

    def reset(self) -> None:
        self._index = 0

    def command(self, state: VehicleState, route: Sequence[Waypoint]) -> ControlCommand:
        if not route:
            return ControlCommand.stopped("empty route")
        while self._index < len(route):
            target = route[self._index]
            distance = math.hypot(target.x_m - state.pose.x_m, target.y_m - state.pose.y_m)
            if distance > self.arrival_radius_m:
                break
            self._index += 1
        if self._index >= len(route):
            return ControlCommand.stopped("mission complete")

        target = route[self._index]
        dx, dy = target.x_m - state.pose.x_m, target.y_m - state.pose.y_m
        distance = max(math.hypot(dx, dy), 0.1)
        heading_error = math.atan2(
            math.sin(math.atan2(dy, dx) - state.pose.yaw_rad),
            math.cos(math.atan2(dy, dx) - state.pose.yaw_rad),
        )
        steering_angle = math.atan2(
            2.0 * self.profile.wheelbase_m * math.sin(heading_error), distance
        )
        steering = max(-1.0, min(1.0, steering_angle / self.profile.max_steering_angle_rad))

        speed_error = target.target_speed_mps - state.speed_mps
        throttle = max(0.0, min(1.0, speed_error / self.profile.max_acceleration_mps2))
        brake = max(0.0, min(1.0, -speed_error / self.profile.max_service_deceleration_mps2))
        return ControlCommand(throttle=throttle, brake=brake, steering=steering)
