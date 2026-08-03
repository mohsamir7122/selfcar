from pathlib import Path
import unittest

from selfcar.profile import VehicleProfile
from selfcar.runtime import SimulationRuntime
from selfcar.types import Obstacle, Waypoint


PROFILE = VehicleProfile.load(Path(__file__).parents[1] / "configs" / "generic_midsize.json")


class RuntimeTests(unittest.TestCase):
    def test_route_moves_vehicle(self):
        result = SimulationRuntime(PROFILE).run([Waypoint(12.0, 0.0, 4.0)])
        self.assertGreater(result.final_state.pose.x_m, 10.0)
        self.assertFalse(result.emergency_stop)
        self.assertEqual(result.stop_reason, "mission complete")

    def test_obstacle_stops_vehicle_before_contact(self):
        result = SimulationRuntime(PROFILE).run(
            [Waypoint(30.0, 0.0, 8.0)], [Obstacle(14.0, 0.0, 0.75)]
        )
        self.assertTrue(result.emergency_stop)
        self.assertLess(result.final_state.pose.x_m, 14.0)
        self.assertLess(abs(result.final_state.speed_mps), 0.05)


if __name__ == "__main__":
    unittest.main()
