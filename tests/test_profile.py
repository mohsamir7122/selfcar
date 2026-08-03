import json
from pathlib import Path
import tempfile
import unittest

from selfcar.profile import VehicleProfile


PROFILE = Path(__file__).parents[1] / "configs" / "generic_midsize.json"


class VehicleProfileTests(unittest.TestCase):
    def test_generic_profile_loads(self):
        profile = VehicleProfile.load(PROFILE)
        self.assertEqual(profile.id, "generic_midsize_v1")
        self.assertGreater(profile.max_service_deceleration_mps2, 0)

    def test_unknown_keys_fail_closed(self):
        data = json.loads(PROFILE.read_text())
        data["unverified_magic_power"] = 99
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                VehicleProfile.load(path)


if __name__ == "__main__":
    unittest.main()
