import unittest
from types import SimpleNamespace

import cv2
import numpy as np

from straight_ruler_ball import rim_candidates


class UpperRimTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.full((100, 180, 3), 65, np.uint8)
        self.rail = SimpleNamespace(valid=True, edge_profile=np.full(180, 66.))
        self.bounds = (20, 160)

    def dots(self):
        for x, y in ((79, 46), (95, 46), (82, 56), (94, 57)):
            cv2.circle(self.frame, (x, y), 2, (245, 245, 245), -1)

    def detect(self):
        return rim_candidates(self.frame, cv2.cvtColor(self.frame, cv2.COLOR_BGR2GRAY),
                              self.rail, self.bounds)

    def test_reflections_alone_do_not_supply_a_rim(self):
        self.dots()
        self.assertEqual(self.detect(), [])

    def test_occluded_ball_needs_live_rail_and_local_circle(self):
        cv2.circle(self.frame, (87, 59), 22, (25, 25, 25), -1)
        self.dots()
        self.frame[66:] = 225
        candidates = self.detect()
        self.assertEqual(len(candidates), 1)
        self.assertLess(abs(candidates[0].x - 87), 4)
        self.rail.valid = False
        self.assertEqual(self.detect(), [])
        self.rail.valid = True
        self.bounds = (110, 175)
        self.assertEqual(self.detect(), [])
