from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parent))
from pedestrian_routes import people_305,WanderRoute,walking_command
from lab_scene import get_scene,add_lab
from prepare import scene_signature


class PedestrianTests(unittest.TestCase):
    def test_random_routes_follow_graph_and_repeat_with_the_same_seed(self):
        graph=people_305()[0]['wander'];a,b=WanderRoute(graph,42),WanderRoute(graph,42)
        sequences=[]
        for r in (a,b):
            record=[]
            for _ in range(30):
                previous=r.current
                for n in r.remaining:
                    self.assertIn(n,r.edges[previous]);previous=n
                record.append(tuple(r.remaining));r.current=r.remaining[-1];r.new_trip()
            sequences.append(record)
        self.assertEqual(*sequences);self.assertGreater(len(set(sequences[0])),3)

    def test_people_do_not_slide_sideways_or_instantly_accelerate(self):
        v,w=walking_command((0,0,0),(0,3),.45,(0,0),.1)
        self.assertLess(v,.001);self.assertLessEqual(w,.18+1e-9)
        v,_=walking_command((0,0,0),(3,0),.45,(0,0),.1)
        self.assertAlmostEqual(v,.04)

    def test_new_people_do_not_change_static_map_or_mapping(self):
        a,b=ET.Element('world'),ET.Element('world');scene=get_scene('305')
        add_lab(a,scene,include_people=False);add_lab(b,scene,include_people=True)
        self.assertEqual(scene_signature(a),scene_signature(b));self.assertEqual(len(scene['people']),2)
        for actor in scene['people']:
            self.assertIsNone(a.find(f"model[@name='{actor['name']}']"))

    def test_305_proxies_are_distinct_and_use_matching_lidar_collision_geometry(self):
        world=ET.Element('world');scene=get_scene('305');add_lab(world,scene)
        for name,shape in [('person_1','cylinder'),('mobile_robot','box')]:
            model=world.find(f"model[@name='{name}']");link=model.find('link')
            self.assertEqual(len(link.findall('visual')),1)
            self.assertEqual(len(link.findall('collision')),1)
            visual=link.find('visual');collision=link.find('collision')
            self.assertIsNotNone(visual.find(f'geometry/{shape}'))
            self.assertEqual(ET.tostring(visual.find('geometry')),ET.tostring(collision.find('geometry')))
            self.assertEqual(visual.findtext('pose'),collision.findtext('pose'))
            self.assertEqual(model.findtext('static'),'false')
            self.assertFalse(any(p.get('filename')=='libg1_sim_visuals.so' for p in model.findall('plugin')))
            self.assertFalse(model.findall('.//mesh'))


if __name__=='__main__':unittest.main()
