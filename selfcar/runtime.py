from __future__ import annotations

from dataclasses import dataclass
from collections.abc import Sequence

from .controller import WaypointFollower
from .dynamics import KinematicBicycle
from .profile import VehicleProfile
from .safety import SafetySupervisor
from .types import ControlCommand, Obstacle, Pose2D, VehicleState, Waypoint


@dataclass(frozen=True)
class SimulationResult:
    final_state: VehicleState
    steps: int
    stop_reason: str
    emergency_stop: bool


class SimulationRuntime:
    def __init__(self, profile: VehicleProfile, dt_s: float = 0.05) -> None:
        self.profile = profile
        self.dt_s = dt_s
        self.model = KinematicBicycle(profile)
        self.controller = WaypointFollower(profile)
        self.safety = SafetySupervisor(profile)

    def run(
        self,
        route: Sequence[Waypoint],
        obstacles: Sequence[Obstacle] = (),
        max_steps: int = 4000,
    ) -> SimulationResult:
        state = VehicleState(Pose2D(), timestamp_s=0.0)
        self.controller.reset()
        last = ControlCommand.stopped("not started")
        latched_stop: ControlCommand | None = None
        for step in range(1, max_steps + 1):
            requested = latched_stop or self.controller.command(state, route)
            last = self.safety.apply(state, requested, obstacles, now_s=state.timestamp_s)
            if last.emergency_stop:
                latched_stop = last
            state = self.model.step(state, last, self.dt_s)
            if latched_stop is not None and abs(state.speed_mps) < 0.05:
                return SimulationResult(state, step, latched_stop.reason, True)
            if requested.reason == "mission complete" and abs(state.speed_mps) < 0.05:
                return SimulationResult(state, step, last.reason or requested.reason, last.emergency_stop)
        return SimulationResult(state, max_steps, "step limit", False)
