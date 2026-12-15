"""Offline aperture checks against the Short10 model and recorded fixture."""
import unittest
from pathlib import Path
from gripper_width import DEFAULT_URDF, Kinematics


class ParallelWidthTest(unittest.TestCase):
    def setUp(self):
        self.model = Kinematics(DEFAULT_URDF, Path(__file__).with_name("calibration.json"))

    def test_pad_gap(self):
        for width in (0, 10, 20, 30, 40, 65.99):
            result = self.model.parallel(width)
            self.assertAlmostEqual(result["pad_gap_min_mm"], width)
            self.assertAlmostEqual(result["computed_width_mm"], width)
            self.assertLess(abs(result["quantized_width_mm"] - width), .08)
        self.assertAlmostEqual(self.model.parallel(30)["reference_gap_mm"], 49.829, places=3)

    def test_old_command(self):
        result = self.model.parallel(30, reference_width=True)
        self.assertAlmostEqual(result["pad_gap_min_mm"], 10.163558, places=5)
        self.assertEqual([s["encoder_ticks"] for s in result["servos"]], [1639, 2457, 2457, 1639])

    def test_recorded_travel(self):
        self.assertEqual(self.model.parallel(10)["outside_recorded_travel_ids"], [3, 4])
        self.assertEqual(self.model.parallel(20)["servos"][-1]["encoder_ticks"], 1719)
        self.assertEqual(self.model.parallel(30)["outside_recorded_travel_ids"], [])

    def test_invalid(self):
        for args in [(-1,), (67,), (30, 10)]:
            with self.assertRaises(ValueError):
                self.model.parallel(*args)

    def test_tilt(self):
        result = self.model.parallel(10, tilt=10)
        self.assertTrue(result["hardware_targets_ready"])
        self.assertEqual([s["encoder_ticks"] for s in result["servos"]], [1872,2338,2338,1872])
        self.assertAlmostEqual(result["quantized_width_mm"], 10.00517, places=4)
        self.assertGreater(result["pad_gap_max_mm"], 17)
        self.assertFalse(self.model.parallel(10, tilt=20)["hardware_targets_ready"])
        with self.assertRaises(ValueError):
            self.model.parallel(10, tilt=26)
