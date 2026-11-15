from pathlib import Path
import math
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock
import xml.etree.ElementTree as ET
import numpy as np
from g1_nav.simulation.scenes.routes import people_305,WanderRoute,walking_command,whole_map_graph,clear_segment
from g1_nav.simulation.scenes.scene import get_scene,add_lab
from g1_nav.simulation.maps import scene_signature,collision_projection,pose_matrix


class PedestrianTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=get_scene('305');cls.world=ET.Element('world')
        add_lab(cls.world,cls.scene,include_people=False)
        with tempfile.TemporaryDirectory() as directory:
            cls.graph=whole_map_graph(cls.world,Path(directory),cls.scene)

    def route(self, actor, seed):
        nodes=self.graph['nodes']
        start=min(range(len(nodes)),key=lambda i:math.dist(nodes[i],actor['start']))
        return WanderRoute({**self.graph,'start':start},seed)

    def test_random_routes_follow_graph_and_repeat_with_the_same_seed(self):
        a,b=[self.route(people_305()[0],42) for _ in range(2)]
        sequences=[]
        for r in (a,b):
            record=[]
            for _ in range(30):
                previous=r.current
                for n in r.remaining:
                    self.assertTrue(clear_segment(self.graph,r.nodes[previous],r.nodes[n]));previous=n
                record.append(tuple(r.remaining));r.current=r.remaining[-1];r.new_trip()
            sequences.append(record)
        self.assertEqual(*sequences);self.assertGreater(len(set(sequences[0])),3)

    def test_both_actors_can_visit_lab_corridor_and_both_ends_of_the_map(self):
        for actor in people_305():
            route=self.route(actor,42);goals=[];doors=set()
            for _ in range(60):
                previous=route.nodes[route.current]
                for index in route.remaining:
                    target=route.nodes[index]
                    if (previous[1]-4.65)*(target[1]-4.65)<0:
                        x=previous[0]+(target[0]-previous[0])*(4.65-previous[1])/(target[1]-previous[1])
                        door=min((-.1,6.11,20.03),key=lambda d:abs(x-d))
                        self.assertLess(abs(x-door),.78);doors.add(door)
                    previous=target
                goals.append(route.nodes[route.remaining[-1]])
                route.current=route.remaining[-1];route.new_trip()
            self.assertTrue(any(y<4. for x,y in goals),actor['name'])
            self.assertTrue(any(y>6. for x,y in goals),actor['name'])
            self.assertTrue(any(x<2. for x,y in goals),actor['name'])
            self.assertTrue(any(x>18. for x,y in goals),actor['name'])
            self.assertEqual(doors,{-.1,6.11,20.03})
        # The observation window is a wall, not another doorway.
        self.assertFalse(clear_segment(self.graph,(10.,3.),(10.,6.)))

    def test_thin_glass_leaves_remain_blocked_between_raster_centres(self):
        for x in (-.88,.68,5.33,6.89,19.25,20.81):
            self.assertFalse(clear_segment(self.graph,(x-.02,5.1),(x+.02,5.1)))

    def test_all_closed_doors_keep_each_actor_inside_its_reachable_region(self):
        from g1_nav.simulation.scenes.lab_305 import set_door_states
        world=ET.Element('world');add_lab(world,self.scene,include_people=False)
        set_door_states(world,'closed')
        with tempfile.TemporaryDirectory() as directory:
            graph=whole_map_graph(world,Path(directory),self.scene)
        for actor in people_305():
            start=min(range(len(graph['nodes'])),key=lambda i:math.dist(graph['nodes'][i],actor['start']))
            route=WanderRoute({**graph,'start':start},42)
            for _ in range(15):
                previous=route.current
                for index in route.remaining:
                    self.assertEqual(route.nodes[index][1]>4.65,actor['start'][1]>4.65)
                    self.assertTrue(clear_segment(graph,route.nodes[previous],route.nodes[index]))
                    previous=index
                route.current=route.remaining[-1];route.new_trip()

    def test_actor_node_reads_sdf_world_from_runtime_cache(self):
        from g1_nav.simulation.scenes.moving_obstacles import Pedestrians,Node
        with tempfile.TemporaryDirectory() as directory:
            cache=Path(directory);sdf=ET.Element('sdf');sdf.append(self.world)
            ET.ElementTree(sdf).write(cache/'lab.sdf')
            # Exercise the launch-to-controller cache contract without DDS,
            # simulator processes, timers or any real command publisher.
            with mock.patch.dict('os.environ',ROS_DOMAIN_ID='84'), \
                 mock.patch.multiple(Node,__init__=mock.Mock(return_value=None),
                    get_parameter=mock.Mock(return_value=SimpleNamespace(value=True)),
                    create_subscription=mock.Mock(),create_publisher=mock.Mock(),
                    create_timer=mock.Mock(),get_logger=mock.Mock()):
                node=Pedestrians(self.scene,cache=cache)
                self.assertEqual(len(node.people),2)
                for person in node.people:
                    ys=[p[1] for p in person['route'].nodes]
                    self.assertLess(min(ys),3.);self.assertGreater(max(ys),10.)

    def test_walking_commands_track_full_map_trips_without_contacting_static_geometry(self):
        segments=[]
        for model in self.world.findall('model'):
            for link in model.findall('link'):
                frame=pose_matrix(model.findtext('pose'))@pose_matrix(link.findtext('pose'))
                for coll in link.findall('collision'):
                    hull=collision_projection(coll.find('geometry'),frame@pose_matrix(coll.findtext('pose')),.03,1.7)
                    if hull is not None:
                        poly=hull.points[hull.vertices]
                        segments.extend(zip(poly,np.roll(poly,-1,axis=0)))
        a,b=np.asarray(segments).transpose(1,0,2);delta=b-a;length2=np.sum(delta*delta,axis=1)
        for actor in people_305():
            route=self.route(actor,17);pose=np.array([*actor['start'],0.]);previous=(0.,0.);arrived=0
            radius=actor['size'][0] if actor['primitive']=='cylinder' else math.hypot(*actor['size'][:2])/2
            for _ in range(12000):
                target=route.target
                if math.dist(pose[:2],target)<=.06:
                    if route.arrive():arrived+=1;route.new_trip()
                v,w=walking_command(pose,target,route.speed,previous,.1);previous=(v,w)
                for step in range(10):
                    pose[:2]+=np.array([math.cos(pose[2]),math.sin(pose[2])])*v*.01;pose[2]+=w*.01
                t=np.clip(np.sum((pose[:2]-a)*delta,axis=1)/length2,0,1)
                distance=np.linalg.norm(pose[:2]-(a+t[:,None]*delta),axis=1).min()
                self.assertGreater(distance,radius,(actor['name'],pose,arrived))
                if arrived==8:break
            self.assertEqual(arrived,8,actor['name'])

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
