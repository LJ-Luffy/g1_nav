"""Surveyed aisle graphs for reproducible trips by simple dynamic obstacles."""
from collections import deque
import math
import random


def people_305():
    laboratory=[(0.,6.25),(3.925,6.25),(7.2,6.25),(14.,6.25),(19.25,6.25),
                (0.,10.5),(3.925,10.5),(7.2,10.5),(14.,11.1),(19.25,11.1),(7.2,11.1)]
    corridor=[(0.,2.65),(6.1,2.65),(13.,2.65),(20.,2.65),(0.,3.35),(6.1,3.35),(13.,3.35),(20.,3.35)]
    graphs=[(laboratory,[(0,1),(1,2),(2,3),(3,4),(5,6),(6,7),(7,10),(10,8),(8,9),(0,5),(1,6),(2,7),(4,9)],5),
            (corridor,[(0,1),(1,2),(2,3),(4,5),(5,6),(6,7),(0,4),(1,5),(2,6),(3,7)],5)]
    # These are test envelopes, not measurements of a particular person/AMR.
    # Rendering, collision and lidar all use the same primitive dimensions.
    proxies=[dict(name='person_1',primitive='cylinder',size=(.24,1.70),color=(.95,.48,.12,1.)),
             dict(name='mobile_robot',primitive='box',size=(.60,.45,.55),color=(.12,.42,.85,1.))]
    return [dict(proxy,start=nodes[start],speed=.42,pause=1.,
                 wander=dict(nodes=nodes,edges=edges,start=start))
            for proxy,(nodes,edges,start) in zip(proxies,graphs)]


class WanderRoute:
    def __init__(self, graph, seed):
        self.nodes=graph['nodes'];self.current=graph['start'];self.rng=random.Random(seed)
        self.edges={i:[] for i in range(len(self.nodes))}
        for a,b in graph['edges']:self.edges[a].append(b);self.edges[b].append(a)
        self.remaining=[];self.new_trip()

    def new_trip(self):
        choices=[i for i,p in enumerate(self.nodes) if i!=self.current and
                 math.dist(p,self.nodes[self.current])>=2.]
        goal=self.rng.choice(choices);queue=deque([self.current]);previous={self.current:None}
        while queue:
            node=queue.popleft()
            if node==goal:break
            neighbors=list(self.edges[node]);self.rng.shuffle(neighbors)
            for nxt in neighbors:
                if nxt not in previous:previous[nxt]=node;queue.append(nxt)
        route=[goal]
        while route[-1]!=self.current:route.append(previous[route[-1]])
        self.remaining=list(reversed(route[:-1]))
        self.speed=self.rng.uniform(.30,.48);self.pause=self.rng.uniform(.7,2.5)

    @property
    def target(self):return self.nodes[self.remaining[0]]

    def arrive(self):
        self.current=self.remaining.pop(0)
        return not self.remaining


def walking_command(pose,target,speed,previous,dt):
    """People face travel, accelerate gradually and turn without sliding sideways."""
    x,y,yaw=pose;dx,dy=target[0]-x,target[1]-y;distance=math.hypot(dx,dy)
    turn=math.remainder(math.atan2(dy,dx)-yaw,2*math.pi)
    desired=min(speed,1.4*distance)*max(0.,math.cos(turn))**2
    angular=max(-1.,min(1.,1.8*turn))
    dt=max(0.,min(.2,dt))
    linear=previous[0]+max(-.7*dt,min(.4*dt,desired-previous[0]))
    angular=previous[1]+max(-1.8*dt,min(1.8*dt,angular-previous[1]))
    return linear,angular
