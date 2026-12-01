import unittest
import numpy as np
import cv2


class RulerSetupTest(unittest.TestCase):
    def test_ticks_from_real_edge_and_spacing(self):
        from setup_ruler import paper_edges, metric_ticks
        g = np.full((90, 520), 30, np.uint8)
        g[30:60, 5:515] = 220
        for x in range(10, 511, 5):
            cv2.line(g, (x,30), (x,40 if (x-10)%50==0 else 33), 10, 1)
        top, bottom = paper_edges(g, (5,20,510,48))
        self.assertLess(abs(top[250]-30), 2)
        self.assertGreater(bottom[250], 55)
        ticks = metric_ticks(g, (5,20,510,48), top, bottom, [(160,34),(360,34)], [8,12], 5,15)
        self.assertLessEqual(abs(ticks[9]-210),2)
        self.assertLessEqual(abs(ticks[15]-510),2)

    def test_blank_roi_fails(self):
        from setup_ruler import paper_edges
        with self.assertRaises(ValueError):
            paper_edges(np.zeros((100,500),np.uint8),(0,0,500,100))
