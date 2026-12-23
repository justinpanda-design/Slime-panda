"""Offline checks for imu_validate.py; no dataset required."""

import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import imu_validate as imu


class ValidationTests(unittest.TestCase):
    def test_body_increment_and_sign(self):
        # Start at +90 around X, then +90 around local Y.
        q = imu.advance(imu.unit((1, 1, 0, 0)), (0, math.pi / 2, 0), 1)
        self.assertAlmostEqual(imu.error(q, (-0.5,) * 4), 0, places=5)
        self.assertAlmostEqual(imu.error(q, (1, 0, 0, 0)), 120)
        self.assertEqual(imu.advance(q, (0, 0, 0), 1), q)

    def test_forecast_uses_only_start_rate_and_integration_never_reseeds(self):
        identity = (1, 0, 0, 0)
        rate = (0, 0, math.pi / 2)
        ref = [identity] + [None] * 5 + [(math.sqrt(0.5), 0, 0, math.sqrt(0.5))]
        gyro = [rate] + [(0, 0, 0)] * 6
        hold, forecast, drift = imu.score(6, [1] * 7, gyro, ref)
        self.assertAlmostEqual(hold[0], 90)
        self.assertAlmostEqual(forecast[0], 0)
        self.assertAlmostEqual(drift[0], 75)

    def test_movement_break_and_missing_endpoint(self):
        ref = [(1, 0, 0, 0)] * 16
        ref[1] = imu.unit((math.nan, 0, 0, 0))
        moving = [1] * 8 + [0] + [1] * 7
        hold, forecast, drift = imu.score(6, moving, [(0, 0, 0)] * 16, ref)
        self.assertEqual((len(hold), len(forecast), len(drift)), (2, 2, 13))

    def test_cache_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(
            imu.urllib.request, "urlopen"
        ) as network:
            path = Path(directory) / "fixture"
            with self.assertRaisesRegex(ValueError, "Missing"):
                imu.verified(path, "bad", False)
            path.write_bytes(b"invalid")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                imu.verified(path, "bad", True)
            network.assert_not_called()

    def test_summary(self):
        self.assertEqual(imu.summary([0] * 19 + [10]), "2.2361/0.0000")


if __name__ == "__main__":
    unittest.main()
