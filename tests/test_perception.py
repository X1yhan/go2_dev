import unittest
import numpy as np
from arm_bench import rgbd, detection

class PerceptionTests(unittest.TestCase):
    def test_depth_units_and_invalid(self):
        got = rgbd.depth_metres(np.array([[500, 0, 65535]], np.uint16), '16UC1')
        self.assertAlmostEqual(got[0, 0], .5)
        self.assertTrue(np.isnan(got[0, 1]))
        self.assertTrue(np.isnan(got[0, 2]))
        with self.assertRaises(ValueError): rgbd.depth_metres(np.ones((2, 2)), '8UC1')
    def test_frame_contract(self):
        k = [500, 0, 10, 0, 500, 10, 0, 0, 1]
        self.assertTrue(rgbd.valid_frame_set((20, 30), (20, 30), k, [1., 1.01, 1.02], 1.1))
        for shape, stamps, now in [((30,20), [1,1,1], 1), ((20,30),[1,2,1],2), ((20,30),[1,1,1],5), ((20,30),[2,2,2],1)]:
            self.assertFalse(rgbd.valid_frame_set((20,30),shape,k,stamps,now))
        self.assertFalse(rgbd.valid_frame_set((20,30),(20,30),[0]*9,[1]*3,1))
    def test_sparse_depth_not_a_surface(self):
        d = np.full((20,20), np.nan, dtype=np.float32); d[10,10]=.3
        self.assertIsNone(detection.measure(d,(10,10,18,18),'box'))
    def test_top_surface_ignores_single_flying_pixel(self):
        d = np.full((20,20), .5, dtype=np.float32); d[10,10]=.051
        u,v,z = detection.measure(d,(10,10,18,18),'box')
        self.assertAlmostEqual(z,.5)
    def test_box_outside_image_returns_none(self):
        self.assertIsNone(detection.measure(np.ones((20,20)),(-100,-100,10,10),'box'))

    def test_top_face_rejects_lower_sides_and_flying_pixels_in_base_frame(self):
        depth = np.full((40, 40), .4, dtype=np.float32)
        depth[10:30, 10:30] = .35
        depth[11, 11] = .12
        mask = np.ones_like(depth, dtype=np.uint8)
        center = detection.top_surface_center(
            depth, (20, 20, 38, 38), mask,
            [100, 0, 19.5, 0, 100, 19.5, 0, 0, 1],
            (.2, -.1, .42), (1., 0., 0., 0.))
        np.testing.assert_allclose(center, (.2, -.1, .07), atol=.002)
