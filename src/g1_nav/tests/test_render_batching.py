"""Surface and scene contracts for Gazebo's static-box batching."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from g1_nav.simulation.maps import scene_signature
from g1_nav.simulation.rendering.batching import batch_static_boxes
from g1_nav.simulation.scenes.objects import _assembly, _part


class RenderBatchingTests(unittest.TestCase):
    def test_box_faces_keep_planes_normals_and_parent_frames(self):
        world = ET.Element('world')
        model, link = _assembly(world, 'bench', 5, 7, yaw=.4)
        _part(link, 'a', (1, 2, 3), (2, 4, 6), (1, 1, 1, 1))
        _part(link, 'b', (-2, 0, 0), (2, 4, 6), (1, 1, 1, 1),
              rpy=(0, 0, np.pi/2))
        original_pose = model.findtext('pose')
        collisions = [ET.tostring(c) for c in world.findall('.//collision')]
        signature = scene_signature(world)
        with tempfile.TemporaryDirectory() as directory:
            result = batch_static_boxes(world, directory)
            file = next(Path(directory).glob('*.obj'))
            rows = [line.split() for line in file.read_text().splitlines()]
        self.assertEqual(result['visuals_after'], 1)
        self.assertEqual(model.findtext('pose'), original_pose)
        self.assertEqual(scene_signature(world), signature)
        self.assertEqual([ET.tostring(c) for c in world.findall('.//collision')], collisions)
        vertices = np.array([r[1:] for r in rows if r[0] == 'v'], dtype=float)
        normals = np.array([r[1:] for r in rows if r[0] == 'vn'], dtype=float)
        # Rotation swaps the second box's X/Y extents; translations stay local.
        np.testing.assert_allclose(vertices[:8].min(axis=0), [0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(vertices[:8].max(axis=0), [2, 4, 6], atol=1e-12)
        np.testing.assert_allclose(vertices[8:].min(axis=0), [-4, -1, -3], atol=1e-12)
        np.testing.assert_allclose(vertices[8:].max(axis=0), [0, 1, 3], atol=1e-12)
        for row in rows:
            if row[0] != 'f':
                continue
            indices = [list(map(int, value.split('//'))) for value in row[1:]]
            a, b, c = [vertices[i-1] for i, _ in indices]
            normal = np.cross(b-a, c-a)
            normal /= np.linalg.norm(normal)
            np.testing.assert_allclose(normal, normals[indices[0][1]-1], atol=1e-12)

    def test_glass_dynamic_objects_and_cutaway_wall_stay_authored(self):
        world = ET.Element('world')
        for name, static, color in [('glass', True, (1, 1, 1, .2)),
                                    ('cart', False, (1, 1, 1, 1)),
                                    ('corridor_outer_wall', True, (1, 1, 1, 1))]:
            _, link = _assembly(world, name, 0, 0, static=static)
            for i in range(2):
                _part(link, str(i), (i, 0, 0), (1, 1, 1), color)
        before = ET.tostring(world)
        with tempfile.TemporaryDirectory() as directory:
            result = batch_static_boxes(world, directory)
        self.assertEqual(result['batches'], 0)
        self.assertEqual(ET.tostring(world), before)


if __name__ == '__main__':
    unittest.main()
