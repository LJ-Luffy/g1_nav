"""Check surface observability, independently of a running simulator."""
import unittest
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0,str(Path(__file__).resolve().parent))
from prepare import SENSOR_MODEL
from common import expand_config, sensor_in_base


class LidarSamplingTests(unittest.TestCase):
    def test_floor_neighbours_span_a_surface_instead_of_one_scan_ring(self):
        # FAST-LIO estimates planes from five map neighbours. A 16-ring grid
        # leaves many five-point neighbourhoods almost collinear after 20 cm
        # map sampling, even though the full cloud looks dense in RViz.
        model=SENSOR_MODEL
        az,el=np.meshgrid(np.linspace(-np.pi,np.pi,model['horizontal_samples']),
            np.deg2rad(np.linspace(model['vertical_min_deg'],model['vertical_max_deg'],
                                  model['vertical_samples'])))
        rays=np.column_stack([(np.cos(el)*np.cos(az)).ravel(),
                              (np.cos(el)*np.sin(az)).ravel(),np.sin(el).ravel()])
        rotation,position=sensor_in_base(expand_config({}))
        rays=rays@rotation.T
        distances=-position[2]/rays[:,2]
        valid=(distances>.1)&(distances<6.)
        points=rays[valid]*distances[valid,None]
        _,ids=np.unique(np.floor(points/.2).astype(int),axis=0,return_index=True)
        points=points[ids]
        neighbours=cKDTree(points).query(points,k=6)[1][:,1:]
        patches=points[neighbours];patches-=patches.mean(axis=1)[:,None]
        singular=np.linalg.svd(patches,compute_uv=False)
        line_ratio=singular[:,1]/np.maximum(singular[:,0],1e-9)
        self.assertLess(float(np.mean(line_ratio<.1)),.10,
                        'Too many floor patches collapse onto one scan ring')

    def test_sampling_budget_stays_near_device_point_rate(self):
        rays_per_second=(SENSOR_MODEL['horizontal_samples']*
                         SENSOR_MODEL['vertical_samples']*SENSOR_MODEL['packet_rate'])
        self.assertGreaterEqual(rays_per_second,180000)
        self.assertLessEqual(rays_per_second,220000)


if __name__=='__main__':unittest.main()
