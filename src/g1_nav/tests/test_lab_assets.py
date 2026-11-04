"""Asset frame registration, using tiny local GLBs rather than downloads."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
from g1_nav.simulation.assets import lab_assets
from g1_nav.simulation.scenes.scanned_lab import _measured_asset
from g1_nav.simulation.prepare import collision_projection, pose_matrix


@unittest.skipUnless(importlib.util.find_spec('trimesh'), 'run with the asset converter environment')
class AssetFrameTests(unittest.TestCase):
    def setUp(self):
        import trimesh
        self.temporary=tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root=Path(self.temporary.name)
        self.source=self.root/'source';self.output=self.root/'converted';self.output.mkdir()
        # Same instrument in two authoring frames; URDF stays Z-up in both.
        assets={}
        for key,extents,center,rotation in (
                ('y_up', [.72,.37,.68], [0,.185,0], [90,0,0]),
                ('z_up', [.72,.68,.37], [0,0,.185], [0,0,0])):
            folder=self.source/key;folder.mkdir(parents=True)
            mesh=trimesh.creation.box(extents=extents)
            mesh.apply_translation(center)
            (folder/'model.glb').write_bytes(trimesh.Scene(mesh).export(file_type='glb'))
            (folder/'model.urdf').write_text('<robot name="fixture"><link name="body">'
                '<collision><origin xyz="0 0 0.185"/>'
                '<geometry><box size="0.72 0.68 0.37"/></geometry>'
                '</collision></link></robot>')
            assets[key]=dict(label=key,visual_rpy_deg=rotation)
        spec=dict(assets=assets,source='local fixture',revision='test',license='test',
                  credit='test',modifications='test')
        with patch.object(lab_assets,'manifest',return_value=spec):
            lab_assets.convert(self.source,self.output)
        self.index=json.loads((self.output/'index.json').read_text())

    def test_bounds_and_exported_vertices_share_the_urdf_z_up_frame(self):
        import trimesh
        expected=[[-.36,-.34,0],[.36,.34,.37]]
        for key,asset in self.index['assets'].items():
            with self.subTest(asset=key):
                np.testing.assert_allclose(asset['bounds'],expected,atol=1e-7)
                for visual in asset['visuals']:
                    mesh=trimesh.load(self.output/visual['file'],force='mesh')
                    np.testing.assert_allclose(mesh.bounds,expected,atol=1e-7)
                self.assertEqual(asset['collisions'][0]['pose'],[0,0,.185,0,0,0])

    def test_measured_centrifuge_proxy_does_not_protrude_into_aisle(self):
        expected=[10.52,7.82,.808,11.26,8.5,1.43]
        for key in self.index['assets']:
            with self.subTest(asset=key):
                world=ET.Element('world')
                _measured_asset(world,dict(name='central_centrifuge',kind=key,bounds=expected),self.index)
                model=world.find('model');coll=model.find('.//collision')
                hull=collision_projection(coll.find('geometry'),
                    pose_matrix(model.findtext('pose'))@pose_matrix(coll.findtext('pose')),0,2)
                points=hull.points[hull.vertices]
                np.testing.assert_allclose(points.min(axis=0),expected[:2],atol=1e-7)
                np.testing.assert_allclose(points.max(axis=0),expected[3:5],atol=1e-7)
                # This is the world position of the user's spurious return.
                self.assertFalse(np.all(hull.equations[:,:2]@np.array([10.55,7.25])+hull.equations[:,2]<=0))


class AssetManifestTests(unittest.TestCase):
    def test_corrections_are_explicit_only_for_the_two_y_up_sources(self):
        corrected={key:info['visual_rpy_deg'] for key,info in lab_assets.manifest()['assets'].items()
                   if 'visual_rpy_deg' in info}
        self.assertEqual(corrected,{'agilent_hplc1260':[90,0,0],'eppendorf_5910ri':[90,0,0]})
