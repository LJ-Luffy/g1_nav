"""Offline scene contracts; no simulator, downloads, SDK or robot connection."""
import math
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.ndimage import binary_dilation,label

from g1_nav.configuration.common import expand_config
from g1_nav.simulation.scenes.scene import get_scene,add_lab
from g1_nav.simulation.maps import collision_projection,pose_matrix,scene_signature,make_map
from g1_nav.simulation.tasks import targets,active_simulation


class CollisionProjectionTests(unittest.TestCase):
    def test_tilted_column_is_clipped_to_height_band_before_projection(self):
        shape=ET.fromstring('<geometry><box><size>.1 .1 2</size></box></geometry>')
        hull=collision_projection(shape,pose_matrix(f'0 0 1.5 0 {math.pi/4} 0'),.08,1.)
        self.assertIsNotNone(hull)
        self.assertLess(hull.points[:,0].max(),-.35)
        self.assertLess(hull.points[:,0].min(),-.65)

    def test_wheel_is_supported_and_high_object_does_not_mark_floor(self):
        shape=ET.fromstring('<geometry><cylinder><radius>.1</radius><length>.05</length></cylinder></geometry>')
        hull=collision_projection(shape,pose_matrix(f'0 0 .07 {math.pi/2} 0 0'),.08,1.4)
        self.assertGreater(hull.points[:,0].max(),.09)
        self.assertLess(hull.points[:,1].max(),.026)
        shape=ET.fromstring('<geometry><box><size>1 1 .1</size></box></geometry>')
        self.assertIsNone(collision_projection(shape,pose_matrix('0 0 2 0 0 0'),.08,1.4))


class LaboratoryLayoutTests(unittest.TestCase):
    def world(self,name):
        world=ET.Element('world');add_lab(world,get_scene(name),assets=None)
        return world

    def test_editing_scene_yaml_updates_model_position_and_start(self):
        from unittest.mock import patch
        from g1_nav.simulation.scenes import scene as scene_config
        layout = scene_config.load_layout('normal')
        table = next(item for item in layout['objects'] if item.get('name') == 'bench_island')
        table['x'] += .75
        layout['scene']['start'] = [2.5, 2.0, 0.0]
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            (folder / 'normal.yaml').write_text(yaml.safe_dump(layout))
            with patch.object(scene_config, 'CONFIG_DIR', folder):
                definition = get_scene('normal')
                world = ET.Element('world')
                add_lab(world, definition, include_people=False, assets=None)
        self.assertEqual(definition['start'], [2.5, 2.0, 0.0])
        model = world.find("model[@name='bench_island']")
        self.assertAlmostEqual(float(model.findtext('pose').split()[0]), 6.75)
        self.assertGreater(len(model.findall('.//collision')), 0)

    def test_map_signature_ignores_appearance_and_dynamic_obstacles(self):
        world=self.world('normal');before=scene_signature(world)
        world.find('.//visual/material/diffuse').text='1 0 0 1'
        world.find("model[@name='person_1']/pose").text='10 3 0 0 0 0'
        self.assertEqual(scene_signature(world),before)
        world.find("model[@name='bench_island']/pose").text='6.5 5 0 0 0 0'
        self.assertNotEqual(scene_signature(world),before)

    def test_bench_and_chair_have_supports_and_dynamic_chair_is_not_static_map(self):
        world=self.world('normal')
        bench=world.find("model[@name='bench_island']")
        self.assertGreaterEqual(len(bench.findall('.//collision')),4)
        chair=world.find("model[@name='chair']")
        self.assertEqual(chair.findtext('static'),'false')
        self.assertEqual(len(chair.findall('.//collision')),6)
        signature=scene_signature(world);world.remove(chair)
        self.assertEqual(scene_signature(world),signature)

    def test_stale_simulation_marker_is_rejected_before_creating_ros_clients(self):
        with tempfile.TemporaryDirectory() as d:
            marker=Path(d)/'active.json'
            marker.write_text(json.dumps(dict(task='navigation',map_source='scene',backend='mujoco',pid=2147483647,
                boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),cache='unused')))
            with self.assertRaisesRegex(ValueError,'仿真已退出'):active_simulation(marker)

    def test_all_named_test_goals_have_clearance_and_connected_routes(self):
        for name in ('normal','complex'):
            with self.subTest(scene=name),tempfile.TemporaryDirectory() as d:
                scene=get_scene(name);world=self.world(name)
                make_map(world,Path(d),scene,expand_config({}))
                info=yaml.safe_load((Path(d)/'map.yaml').read_text());res=info['resolution']
                data=(Path(d)/'map.pgm').read_bytes().split(b'\n',3)
                w,h=map(int,data[1].split());image=np.frombuffer(data[3],dtype='u1').reshape(h,w)[::-1]
                # A 40 cm reference-centre clearance, independent of planner tuning.
                r=math.ceil(.4/res);yy,xx=np.mgrid[-r:r+1,-r:r+1]
                blocked=binary_dilation(image==0,structure=xx*xx+yy*yy<=r*r)
                regions,_=label(~blocked)
                def cell(p):return int((p[1]-info['origin'][1])/res),int((p[0]-info['origin'][0])/res)
                start=regions[cell(scene['start'])];self.assertNotEqual(start,0)
                for case in ('basic','workstations','patrol'):
                    for goal in targets(scene,case):
                        self.assertEqual(regions[cell(goal['pose'])],start,(name,case,goal))


if __name__=='__main__':unittest.main()
