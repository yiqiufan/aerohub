#!/usr/bin/env python3
"""Policy-only radial adjustment; physical safety endpoints must stay immutable."""
from pathlib import Path
import sys
import unittest

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_adapter/native/navigation_runner/python'))
from navrl_observation import encode


class ClearanceTest(unittest.TestCase):
    def encode(self,rays,clearance):
        return encode([0,0,2],[0,0,0],[10,0,2],[1,0,0],rays,[],
                      detector_ready=True,robot_radius=.75,static_clearance=clearance)

    def test_only_finite_hits_contract_and_original_geometry_survives(self):
        rays=np.tile([4.,0.,2.],(144,1))
        rays[0]=[2.,0.,2.];rays[1]=[.2,0.,2.]
        rays[2]=[3.9999998,0.,2.]
        original=rays.copy()
        baseline=self.encode(rays,0.)
        result=self.encode(rays,.45)
        np.testing.assert_array_equal(rays,original)
        values=np.asarray(result['lidar']).reshape(-1)
        self.assertAlmostEqual(values[0],2.45,places=5)
        self.assertEqual(values[1],4.)
        np.testing.assert_allclose(values[2:],np.asarray(baseline['lidar']).reshape(-1)[2:])
        for field in ['state','direction','dynamic_obstacle']:
            self.assertEqual(result[field],baseline[field])

    def test_sampled_spheres_extend_to_neighbor_angles_only_from_real_hits(self):
        angles=np.arange(144)*2*np.pi/144
        rays=np.stack([4*np.cos(angles),4*np.sin(angles),np.full(144,2.)],axis=1)
        rays[0]=[2.,0.,2.];original=rays.copy()
        result=encode([0,0,2],[0,0,0],[10,0,2],[1,0,0],rays,[],
            detector_ready=True,robot_radius=.75,static_clearance=.45,static_geometry='sampled_spheres')
        lidar=np.asarray(result['lidar']).reshape(-1)
        self.assertAlmostEqual(lidar[0],2.45,places=5)
        self.assertGreater(lidar[1],2.)
        self.assertAlmostEqual(lidar[72],0.,places=5)
        np.testing.assert_array_equal(rays,original)
        empty=original.copy();empty[0]=[4.,0.,2.]
        encoded=encode([0,0,2],[0,0,0],[10,0,2],[1,0,0],empty,[],
            detector_ready=True,static_clearance=.45,static_geometry='sampled_spheres')
        np.testing.assert_allclose(encoded['lidar'],0.,atol=1e-6)

    def test_invalid_clearance_rejected(self):
        rays=np.tile([4.,0.,2.],(144,1))
        for value in [-.1,4.,float('nan'),float('inf')]:
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.encode(rays,value)


if __name__=='__main__':
    unittest.main()
