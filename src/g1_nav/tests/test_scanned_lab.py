from g1_nav.simulation.scenes.scene import load_layout
from g1_nav.simulation.scenes.lab_305 import geometry_numbers
"""Survey frame and explicit scene corrections, without a running simulator."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import g1_nav.mapping.import_scan as scan
from g1_nav.simulation.scenes.scene import get_scene,add_lab
from g1_nav.simulation.maps import scene_signature


class SurveyTests(unittest.TestCase):
    def test_machine_roundoff_does_not_change_collision_geometry_text(self):
        self.assertEqual(geometry_numbers([.11953237264254112,-1e-17]),
                         geometry_numbers([.11953237264254110,1e-17]))
        self.assertNotEqual(geometry_numbers([.12]),geometry_numbers([.121]))

    def test_frame_is_rigid_and_floor_is_level(self):
        layout=load_layout('305');t=scan.source_transform(layout)
        np.testing.assert_allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-8)
        n=np.array(layout['frame']['floor_normal']);p=-layout['frame']['floor_offset']*n
        self.assertAlmostEqual((t@np.r_[p,1])[2],0.,places=6)
        self.assertAlmostEqual(np.linalg.det(t[:3,:3]),1.,places=7)

    def test_removed_mobile_and_empty_area_keep_floor_not_obstacle(self):
        layout=load_layout('305')
        for bounds in layout['cleanup']['mobile_robots']+layout['cleanup']['confirmed_empty']:
            x,y=(np.array(bounds[:2])+bounds[2:])/2
            keep=scan.permitted_points(np.array([[x,y,0.],[x,y,.6]]),layout)
            np.testing.assert_array_equal(keep,[True,False])
        self.assertFalse(scan.permitted_points(np.array([[40,40,1.]]),layout)[0])

    def test_two_benches_leave_the_requested_perpendicular_aisle(self):
        left,right=load_layout('305')['benches'][:2];a,b=left['bounds'],right['bounds']
        self.assertGreater(b[0]-a[2],1.)
        self.assertEqual(a[1::2],b[1::2])
        self.assertTrue(left['completed'] and right['completed'])

    def test_same_model_for_both_engines_and_no_voxel_geometry(self):
        a,b=ET.Element('world'),ET.Element('world');scene=get_scene('305')
        add_lab(a,scene,include_people=False,backend='gazebo')
        add_lab(b,scene,include_people=False,backend='mujoco')
        self.assertEqual(scene_signature(a),scene_signature(b))
        self.assertLess(len(a.findall('.//collision')),2000)
        self.assertIsNone(a.find("model[@name='scan305']"))
        self.assertIsNone(a.find("model[@name='hexagonal_lab_lighting']"))
        for door in load_layout('305')['doors']:
            for model in a.findall('model'):
                if not model.get('name').startswith('south_wall_'):continue
                pose=np.fromstring(model.findtext('pose'),sep=' ')
                size=np.fromstring(model.findtext('.//collision/geometry/box/size'),sep=' ')
                self.assertFalse(abs(pose[0]-door['x'])<size[0]/2)

    def test_all_confirmed_empty_regions_keep_upper_fixed_geometry(self):
        layout=load_layout('305')
        for bounds in layout['cleanup']['confirmed_empty']:
            x,y=(np.array(bounds[:2])+bounds[2:])/2
            keep=scan.permitted_points(np.array([[x,y,.5],[x,y,2.6]]),layout)
            mobile=any(scan.in_bounds(np.array([[x,y]]),r)[0] for r in layout['cleanup']['mobile_robots'])
            np.testing.assert_array_equal(keep,[False,not mobile])

    def test_three_equal_glass_doors_and_observation_windows(self):
        data=load_layout('305')
        self.assertEqual(len(data['doors']),3)
        self.assertEqual(len(data['windows']),3)
        self.assertEqual(len({(d['width'],d['height'],d['kind']) for d in data['doors']}),1)
        self.assertTrue(all(d['kind']=='double_glass' for d in data['doors']))
        self.assertLess(min(p[0] for p in data['scene']['room']),-1.)

    def test_confirmed_door_locations_and_all_leaves_open_into_lab(self):
        data=load_layout('305');doors=data['doors']
        self.assertLess(doors[0]['x'],.5)
        self.assertTrue(all(abs(d['x']-13.67)>1. for d in doors))
        world=ET.Element('world');add_lab(world,get_scene('305'),include_people=False)
        for door in doors:
            for i in range(2):
                leaf=world.find("model[@name='"+door['name']+'_leaf_'+str(i)+"']")
                pose=np.fromstring(leaf.findtext('pose'),sep=' ')
                self.assertGreater(pose[1],door['y'])

    def test_measured_equipment_bays_on_corridor_and_east_wall(self):
        data=load_layout('305');furniture={x['name']:x for x in data['wall_furniture']}
        self.assertAlmostEqual(furniture['front_west_instruments']['bounds'][3],5.12)
        self.assertAlmostEqual(furniture['front_east_instruments']['bounds'][3],5.10)
        self.assertIn('east_open_automation',{x['name'] for x in data['equipment']})

    def test_east_recess_does_not_cut_through_the_instrument_rack(self):
        room=np.asarray(load_layout('305')['scene']['room']);crossings=[]
        for a,b in zip(room,np.roll(room,-1,axis=0)):
            if min(a[1],b[1])<9.<max(a[1],b[1]):
                crossings.append(a[0]+(b[0]-a[0])*(9.-a[1])/(b[1]-a[1]))
        self.assertGreater(max(crossings),21.25)

    def test_tabletop_geometry_uses_each_measured_height(self):
        world=ET.Element('world');add_lab(world,get_scene('305'),include_people=False)
        for bench in load_layout('305')['benches']:
            model=world.find("model[@name='bench_"+bench['name']+"']")
            coll=model.find("link/collision[@name='countertop_collision']")
            pose=np.fromstring(coll.findtext('pose'),sep=' ')
            size=np.fromstring(coll.findtext('geometry/box/size'),sep=' ')
            self.assertAlmostEqual(pose[2]+size[2]/2,bench['tabletop_z'],places=6)

    def test_bench_bases_are_solid_cabinets_below_the_counter(self):
        world=ET.Element('world');add_lab(world,get_scene('305'),include_people=False)
        for bench in load_layout('305')['benches']:
            model=world.find("model[@name='bench_"+bench['name']+"']")
            body=model.find("link/collision[@name='cabinet_body_collision']")
            self.assertIsNotNone(body)
            centre=np.fromstring(body.findtext('pose'),sep=' ')[:3]
            size=np.fromstring(body.findtext('geometry/box/size'),sep=' ')
            self.assertTrue(np.all(np.abs(np.array([0.,0.,.4])-centre)<size/2))

    def test_binary_reader_rejects_truncated_payload(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'scan.pcd'
            p.write_bytes(b'FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nPOINTS 2\nDATA binary\n'+bytes(16))
            with self.assertRaisesRegex(ValueError,'byte count'):scan.read_pcd(p)


if __name__=='__main__':unittest.main()
