"""Reproducible full-map trips for simple dynamic obstacles."""
from collections import deque
import heapq
import math
import random


def people_305():
    # These are test envelopes, not measurements of a particular person/AMR.
    # Rendering, collision and lidar all use the same primitive dimensions.
    proxies=[dict(name='person_1',primitive='cylinder',size=(.24,1.70),color=(.95,.48,.12,1.)),
             dict(name='mobile_robot',primitive='box',size=(.60,.45,.55),color=(.12,.42,.85,1.))]
    return [dict(proxy,start=start,speed=.42,pause=1.,wander=dict(full_map=True))
            for proxy,start in zip(proxies,[(3.925,10.5),(6.1,2.65)])]


def clear_segment(graph, a, b):
    """Test the complete segment against inflated static collision cells."""
    import numpy as np
    a,b=np.asarray(a),np.asarray(b);resolution=graph['resolution']
    steps=max(1,math.ceil(float(np.linalg.norm(b-a))/(resolution*.5)))
    points=np.linspace(a,b,steps+1)
    cells=np.floor((points-np.asarray(graph['origin']))/resolution).astype(int)
    free=graph['free'];x,y=cells.T
    return bool(np.all((x>=0)&(y>=0)&(x<free.shape[1])&(y<free.shape[0])) and np.all(free[y,x]))


def whole_map_graph(world, folder, scene):
    """Build once from the actual SDF; both actors can visit the same free floor.

    Reuse the scene collision projector, but keep this actor-only grid in the
    runtime cache. It is never a navigation map or a localization input.
    """
    import numpy as np
    from g1_nav.simulation.prepare import collision_projection,pose_matrix
    if world is None or world.tag!='world':raise ValueError('动态障碍缺少有效的SDF世界')
    resolution=.05
    radius=max(p['size'][0] if p['primitive']=='cylinder' else math.hypot(*p['size'][:2])/2
               for p in scene['people'])
    origin=[scene['origin'][0]-.3,scene['origin'][1]-.3]
    width=math.ceil((scene['width']+.6)/resolution);height=math.ceil((scene['height']+.6)/resolution)
    occupied=np.zeros((height,width),dtype=bool)
    # Expand actual polygons before sampling: a thin glass leaf must not vanish
    # between pixel centres. Include pixel error and 6 cm of tracking allowance.
    margin=radius+.06+math.sqrt(2)*resolution
    for model in world.findall('model'):
        if model.findtext('static','false')!='true' or model.get('name')=='floor':continue
        for link in model.findall('link'):
            frame=pose_matrix(model.findtext('pose'))@pose_matrix(link.findtext('pose'))
            for coll in link.findall('collision'):
                hull=collision_projection(coll.find('geometry'),frame@pose_matrix(coll.findtext('pose')),
                                          .03,max(p['size'][-1] for p in scene['people']))
                if hull is None:continue
                low=np.floor((hull.points.min(axis=0)-margin-origin)/resolution).astype(int)
                high=np.ceil((hull.points.max(axis=0)+margin-origin)/resolution).astype(int)+1
                x0,y0=np.maximum(low,0);x1,y1=np.minimum(high,[width,height])
                if x0>=x1 or y0>=y1:continue
                xx,yy=np.meshgrid(origin[0]+(np.arange(x0,x1)+.5)*resolution,
                                 origin[1]+(np.arange(y0,y1)+.5)*resolution)
                inside=np.ones(xx.shape,dtype=bool)
                for a,b,c in hull.equations:inside &= a*xx+b*yy+c<=margin
                occupied[y0:y1,x0:x1] |= inside
    free=~occupied
    folder.mkdir(parents=True,exist_ok=True)
    (folder/'clearance.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+
                                       np.where(free[::-1],254,0).astype('u1').tobytes())
    graph=dict(nodes=[],edges=[],free=free,origin=origin,resolution=resolution)
    indices={}
    for row in range(0,height,3):
        for col in range(0,width,3):
            if free[row,col]:
                indices[row,col]=len(graph['nodes'])
                graph['nodes'].append((origin[0]+(col+.5)*resolution,origin[1]+(row+.5)*resolution))
    for (row,col),i in indices.items():
        for dy,dx in [(0,3),(3,0),(3,3),(3,-3)]:
            j=indices.get((row+dy,col+dx))
            if j is not None and clear_segment(graph,graph['nodes'][i],graph['nodes'][j]):graph['edges'].append((i,j))
    # Ignore disconnected pockets/outside the room, rather than sampling an
    # unreachable goal. Keep the component containing the original actor spawn.
    nodes=graph['nodes']
    if not nodes:raise ValueError('305场景没有可供动态障碍行走的空地')
    nearest=lambda p:min(range(len(nodes)),key=lambda i:math.dist(nodes[i],p))
    start=nearest(scene['people'][0]['start']);adjacency={i:[] for i in range(len(nodes))}
    for a,b in graph['edges']:adjacency[a].append(b);adjacency[b].append(a)
    queue=deque([start]);component={start}
    while queue:
        for nxt in adjacency[queue.popleft()]:
            if nxt not in component:component.add(nxt);queue.append(nxt)
    if any(nearest(p['start']) not in component for p in scene['people']):
        raise ValueError('305动态障碍的室内与走廊路线不连通，请检查门口碰撞体')
    kept=sorted(component);remap={old:new for new,old in enumerate(kept)}
    graph['nodes']=[nodes[i] for i in kept]
    graph['edges']=[(remap[a],remap[b]) for a,b in graph['edges'] if a in component and b in component]
    return graph


class WanderRoute:
    def __init__(self, graph, seed):
        self.graph=graph
        self.nodes=graph['nodes'];self.current=graph['start'];self.rng=random.Random(seed)
        self.edges={i:[] for i in range(len(self.nodes))}
        for a,b in graph['edges']:self.edges[a].append(b);self.edges[b].append(a)
        self.remaining=[];self.new_trip()

    def new_trip(self):
        choices=[i for i,p in enumerate(self.nodes) if i!=self.current and
                 math.dist(p,self.nodes[self.current])>=2.]
        goal=self.rng.choice(choices);queue=[(0.,self.current)];previous={self.current:None};cost={self.current:0.}
        while queue:
            _,node=heapq.heappop(queue)
            if node==goal:break
            for nxt in self.edges[node]:
                distance=cost[node]+math.dist(self.nodes[node],self.nodes[nxt])
                if distance<cost.get(nxt,math.inf):
                    cost[nxt]=distance;previous[nxt]=node
                    heapq.heappush(queue,(distance+math.dist(self.nodes[nxt],self.nodes[goal]),nxt))
        route=[goal]
        while route[-1]!=self.current:route.append(previous[route[-1]])
        path=list(reversed(route));self.remaining=[]
        # Straight visibility shortcuts avoid stopping at each grid cell.
        while len(path)>1:
            last=next((i for i in range(len(path)-1,0,-1) if 'free' in self.graph and
                       clear_segment(self.graph,self.nodes[path[0]],self.nodes[path[i]])),1)
            self.remaining.append(path[last]);path=path[last:]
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
