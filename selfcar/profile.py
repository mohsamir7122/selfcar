from __future__ import annotations

from dataclasses import dataclass, fields
import json
from pathlib import Path


@dataclass(frozen=True)
class VehicleProfile:
    id: str
    display_name: str
    wheelbase_m: float
    length_m: float
    width_m: float
    mass_kg: float
    max_steering_angle_rad: float
    max_forward_speed_mps: float
    max_reverse_speed_mps: float
    max_acceleration_mps2: float
    max_service_deceleration_mps2: float
    drag_per_second: float
    control_timeout_s: float
    minimum_obstacle_margin_m: float

    @classmethod
    def load(cls, path: str | Path) -> "VehicleProfile":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        expected = {item.name for item in fields(cls)}
        unknown = set(data) - expected
        missing = expected - set(data)
        if unknown or missing:
            raise ValueError(f"invalid profile keys; missing={sorted(missing)}, unknown={sorted(unknown)}")
        profile = cls(**data)
        profile.validate()
        return profile

    def validate(self) -> None:
        positive = {
            "wheelbase_m": self.wheelbase_m,
            "length_m": self.length_m,
            "width_m": self.width_m,
            "mass_kg": self.mass_kg,
            "max_steering_angle_rad": self.max_steering_angle_rad,
            "max_forward_speed_mps": self.max_forward_speed_mps,
            "max_reverse_speed_mps": self.max_reverse_speed_mps,
            "max_acceleration_mps2": self.max_acceleration_mps2,
            "max_service_deceleration_mps2": self.max_service_deceleration_mps2,
            "control_timeout_s": self.control_timeout_s,
            "minimum_obstacle_margin_m": self.minimum_obstacle_margin_m,
        }
        invalid = [name for name, value in positive.items() if value <= 0]
        if invalid or not 0 <= self.drag_per_second < 1:
            raise ValueError(f"unsafe vehicle profile values: {invalid or ['drag_per_second']}")
        if self.wheelbase_m >= self.length_m:
            raise ValueError("wheelbase must be shorter than vehicle length")
