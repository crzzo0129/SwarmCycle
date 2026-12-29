"""Synthetic cases exercise the measurements form without invoking OpenCascade."""
import unittest
if __package__:
    from .screen import FIELDS, screen
else:
    from screen import FIELDS, screen


class WheelScreenTests(unittest.TestCase):
    def test_no_silent_substitution(self):
        self.assertEqual(len(screen({})["missing"]), len(FIELDS))
        self.assertEqual(screen({})["axial_mm"], {})
        self.assertTrue(screen({"shaft_through_12": False})["review"])
        self.assertTrue(screen({"coupler_bore": 8})["review"])
        self.assertTrue(screen({"diameter": 217})["review"])

    def test_guideline_stack(self):
        data = dict(width=46, projection=5.9, seat_minus=23, seat_plus_A=28.9, driven_minus=5.5,
                    driven_plus=5.5, driver_minus=5.5, driver_plus=5.5, belt_width=9, driver_track=9.2)
        result = screen(data)
        self.assertFalse(result["review"])
        self.assertEqual(result["axial_mm"]["带轮侧隔套理论长度"], 6)
        self.assertEqual(result["axial_mm"]["右侧隔套理论长度"], 12.1)
        self.assertEqual(result["axial_mm"]["若反装凸台至60T"], .1)
        self.assertEqual(result["axial_mm"]["20T单侧挡边余量"], .1)
        self.assertTrue(screen(data | {"driver_plus": 6.5})["review"])
        self.assertTrue(screen(data | {"driven_minus": 6.5})["review"])
        self.assertTrue(screen(data | {"driver_track": 8.9})["review"])

    def test_load_and_odometry_are_separate(self):
        result = screen({"loaded_radius": 74, "rollout_per_rev": 465})
        self.assertEqual(result["above_ground_mm"], {"dock": 279, "deck": 384})
        self.assertEqual(result["distance_per_motor_rev_mm_if_3_to_1"], 155)

    def test_invalid_data(self):
        for data in ({"bore": 6}, {"width": -46}, {"driver_plus": float("nan")},
                     {"shaft_through_12": 0}, {"width": True}):
            with self.assertRaises(ValueError):
                screen(data)


if __name__ == "__main__":
    unittest.main()
