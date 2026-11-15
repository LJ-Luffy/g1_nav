"""Point-cloud export precision, independent of sensors and navigation goals."""
import unittest
import numpy as np
from g1_nav.mapping.export_map import voxel_statistics


class VoxelAccumulationTests(unittest.TestCase):
    def test_old_population_keeps_its_weight_when_new_scans_arrive(self):
        first=np.tile([.005,0.,1.],(100,1))
        second=np.tile([.045,0.,1.],(100,1))
        old,count=voxel_statistics(first,.05)
        merged,total=voxel_statistics(np.concatenate([old,second]),.05,
            np.r_[count,np.ones(len(second),dtype=np.int64)])
        np.testing.assert_allclose(merged,[[.025,0.,1.]],atol=1e-8)
        np.testing.assert_array_equal(total,[200])

    def test_chunk_sizes_and_order_do_not_change_the_exported_surface(self):
        rng=np.random.default_rng(7)
        offsets=np.array([[.003,.004,.002],[.103,.004,.002],[-.097,.104,.202]])
        points=np.concatenate([offset+rng.uniform(0,.035,(n,3))
                               for offset,n in zip(offsets,[777,421,158])])
        expected,total=voxel_statistics(points,.05)
        for order in [np.arange(len(points)),np.arange(len(points))[::-1]]:
            merged=np.empty((0,3));counts=np.empty(0,dtype=np.int64)
            for chunk in np.array_split(points[order],29):
                merged,counts=voxel_statistics(np.concatenate([merged,chunk]),.05,
                    np.r_[counts,np.ones(len(chunk),dtype=np.int64)])
            np.testing.assert_allclose(merged,expected,atol=1e-7)
            np.testing.assert_array_equal(counts,total)


if __name__=='__main__':unittest.main()
