from __future__ import annotations

import argparse

from .profile import VehicleProfile
from .runtime import SimulationRuntime
from .types import Obstacle, Waypoint


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the Selfcar deterministic simulation demo")
    parser.add_argument("--profile", default="configs/generic_midsize.json")
    args = parser.parse_args()

    profile = VehicleProfile.load(args.profile)
    route = [Waypoint(10.0, 0.0, 5.0), Waypoint(25.0, 3.0, 4.0)]
    result = SimulationRuntime(profile).run(route, [Obstacle(18.0, 1.5, 0.8)])
    print(
        f"profile={profile.id} steps={result.steps} "
        f"position=({result.final_state.pose.x_m:.2f}, {result.final_state.pose.y_m:.2f}) "
        f"speed={result.final_state.speed_mps:.2f} stop={result.stop_reason!r}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
