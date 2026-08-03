from __future__ import annotations

import math

from .profile import VehicleProfile
from .types import ControlCommand, Pose2D, VehicleState


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class KinematicBicycle:
    """Low-speed deterministic model used only for simulation tests."""

    def __init__(self, profile: VehicleProfile) -> None:
        self.profile = profile

    def step(self, state: VehicleState, command: ControlCommand, dt_s: float) -> VehicleState:
        if dt_s <= 0 or not math.isfinite(dt_s):
            raise ValueError("dt_s must be finite and positive")

        throttle = _clamp(command.throttle, 0.0, 1.0)
        brake = _clamp(command.brake, 0.0, 1.0)
        steering = _clamp(command.steering, -1.0, 1.0)
        if command.emergency_stop:
            throttle, brake = 0.0, 1.0

        direction = -1.0 if command.reverse else 1.0
        acceleration = direction * throttle * self.profile.max_acceleration_mps2
        if abs(state.speed_mps) > 1e-9:
            acceleration -= math.copysign(
                brake * self.profile.max_service_deceleration_mps2,
                state.speed_mps,
            )
            acceleration -= self.profile.drag_per_second * state.speed_mps

        speed = state.speed_mps + acceleration * dt_s
        if state.speed_mps * speed < 0 and brake > 0:
            speed = 0.0
        speed = _clamp(
            speed,
            -self.profile.max_reverse_speed_mps,
            self.profile.max_forward_speed_mps,
        )

        steering_angle = steering * self.profile.max_steering_angle_rad
        yaw_rate = speed * math.tan(steering_angle) / self.profile.wheelbase_m
        yaw = math.atan2(
            math.sin(state.pose.yaw_rad + yaw_rate * dt_s),
            math.cos(state.pose.yaw_rad + yaw_rate * dt_s),
        )
        x_m = state.pose.x_m + speed * math.cos(yaw) * dt_s
        y_m = state.pose.y_m + speed * math.sin(yaw) * dt_s
        return VehicleState(Pose2D(x_m, y_m, yaw), speed, state.timestamp_s + dt_s)
