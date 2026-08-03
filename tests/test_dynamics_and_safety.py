from pathlib import Path
import math
import unittest

from selfcar.dynamics import KinematicBicycle
from selfcar.profile import VehicleProfile
from selfcar.safety import SafetySupervisor
from selfcar.types import ControlCommand, Obstacle, Pose2D, VehicleState


PROFILE = VehicleProfile.load(Path(__file__).parents[1] / "configs" / "generic_midsize.json")


class DynamicsTests(unittest.TestCase):
    def test_acceleration_then_braking(self):
        model = KinematicBicycle(PROFILE)
        state = VehicleState(timestamp_s=0.0)
        for _ in range(20):
            state = model.step(state, ControlCommand(throttle=1.0), 0.1)
        self.assertGreater(state.speed_mps, 0)
        for _ in range(30):
            state = model.step(state, ControlCommand(brake=1.0), 0.1)
        self.assertEqual(state.speed_mps, 0.0)

    def test_reverse_is_bounded(self):
        model = KinematicBicycle(PROFILE)
        state = VehicleState(timestamp_s=0.0)
        for _ in range(100):
            state = model.step(state, ControlCommand(throttle=1.0, reverse=True), 0.1)
        self.assertGreaterEqual(state.speed_mps, -PROFILE.max_reverse_speed_mps)


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.supervisor = SafetySupervisor(PROFILE)

    def test_obstacle_in_lane_triggers_emergency_stop(self):
        state = VehicleState(Pose2D(), speed_mps=10.0, timestamp_s=100.0)
        result = self.supervisor.apply(
            state, ControlCommand(throttle=1.0), [Obstacle(10.0, 0.0)], now_s=100.0
        )
        self.assertTrue(result.emergency_stop)
        self.assertEqual(result.brake, 1.0)

    def test_off_lane_obstacle_does_not_stop(self):
        state = VehicleState(Pose2D(), speed_mps=5.0, timestamp_s=100.0)
        result = self.supervisor.apply(
            state, ControlCommand(throttle=0.2), [Obstacle(5.0, 8.0)], now_s=100.0
        )
        self.assertFalse(result.emergency_stop)

    def test_stale_or_nonfinite_state_fails_closed(self):
        stale = VehicleState(timestamp_s=0.0)
        self.assertTrue(
            self.supervisor.apply(stale, ControlCommand(), now_s=1.0).emergency_stop
        )
        invalid = VehicleState(Pose2D(x_m=math.nan), timestamp_s=1.0)
        self.assertTrue(
            self.supervisor.apply(invalid, ControlCommand(), now_s=1.0).emergency_stop
        )


if __name__ == "__main__":
    unittest.main()
