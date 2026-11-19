"""Keep the verification oracle honest around parallel rays and open gaps."""
import math
import unittest
from simulation.check_care_home import box_range


class LayoutRayTests(unittest.TestCase):
    def test_parallel_and_behind_boxes_do_not_intercept_ray(self):
        self.assertEqual(box_range((-1,1,2,3), 0, 0, 0), math.inf)
        self.assertEqual(box_range((-3,-2,-1,1), 0, 0, 0), math.inf)

    def test_wall_and_furniture_surface_ranges(self):
        self.assertAlmostEqual(box_range((1.2,1.35,-2,2), 0,0,0),1.2)
        self.assertAlmostEqual(box_range((3.7,4.7,-1,1), 2.5,0,0),1.2)
        self.assertAlmostEqual(box_range((-1,1,2,3), 0,0,math.pi/2),2)

    def test_open_door_has_no_false_front_hit(self):
        jambs = [(1.2,1.35,-2,-.6), (1.2,1.35,.6,2)]
        self.assertTrue(all(math.isinf(box_range(box,0,0,0)) for box in jambs))
        self.assertTrue(math.isfinite(box_range(jambs[1],0,0,math.pi/4)))
