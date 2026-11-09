"""共用物体模型：外观、碰撞几何和动态障碍形状。布局保存在config/scenes。"""
import math
import xml.etree.ElementTree as ET

BENCH = (0.52, 0.48, 0.42, 1.0)
FUME = (0.68, 0.72, 0.76, 1.0)
METAL = (0.35, 0.38, 0.40, 1.0)
CABINET = (0.30, 0.36, 0.42, 1.0)
BATH = (0.10, 0.42, 0.55, 1.0)
YELLOW = (0.92, 0.70, 0.08, 1.0)
WALL = (0.88, 0.91, 0.92, 1.0)
WORKTOP = (0.13, 0.18, 0.20, 1.)
WHITE = (0.88, 0.90, 0.88, 1.)

def _child(parent, tag, text=None, **attrs):
    result = ET.SubElement(parent, tag, attrs)
    if text is not None:
        result.text = str(text)
    return result

def _pose(x, y, z, yaw=0.0):
    return f'{x:.6g} {y:.6g} {z:.6g} 0 0 {yaw:.6g}'

def _material(parent, color):
    material = _child(parent, 'material')
    for key in ('ambient', 'diffuse'):
        _child(material, key, ' '.join(f'{v:.3g}' for v in color))

def _model(world, name, x, y, z, yaw=0.0, static=True):
    model = _child(world, 'model', name=name)
    _child(model, 'pose', _pose(x, y, z, yaw))
    _child(model, 'static', 'true' if static else 'false')
    return model

def _inertial(link, mass=20.0):
    inertial = _child(link, 'inertial')
    _child(inertial, 'mass', mass)
    inertia = _child(inertial, 'inertia')
    for key, value in dict(ixx=1.0, iyy=1.0, izz=1.0, ixy=0.0, ixz=0.0, iyz=0.0).items():
        _child(inertia, key, value)

def _box(world, name, x, y, z, sx, sy, sz, color, yaw=0.0,
         static=True, collision=True, gravity=False):
    model = _model(world, name, x, y, z, yaw, static)
    _child(model, 'self_collide', 'false')
    link = _child(model, 'link', name=f'{name}_body')
    if not static:
        _child(link, 'gravity', 'true' if gravity else 'false')
        _inertial(link, 20.0)
    if collision:
        coll = _child(link, 'collision', name='collision')
        _child(coll, 'geometry')
        box = _child(coll.find('geometry'), 'box')
        _child(box, 'size', f'{sx} {sy} {sz}')
        _child(coll, 'pose', '0 0 0 0 0 0')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    box = _child(geometry, 'box')
    _child(box, 'size', f'{sx} {sy} {sz}')
    _material(visual, color)
    return model

def _cylinder(world, name, x, y, z, radius, length, color, yaw=0.0,
              static=True, collision=True):
    model = _model(world, name, x, y, z, yaw, static)
    _child(model, 'self_collide', 'false')
    link = _child(model, 'link', name=f'{name}_body')
    if not static:
        _child(link, 'gravity', 'false')
        _inertial(link, 20.0)
    if collision:
        coll = _child(link, 'collision', name='collision')
        geometry = _child(coll, 'geometry')
        cylinder = _child(geometry, 'cylinder')
        _child(cylinder, 'radius', radius)
        _child(cylinder, 'length', length)
        _child(coll, 'pose', '0 0 0 0 0 0')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    cylinder = _child(geometry, 'cylinder')
    _child(cylinder, 'radius', radius)
    _child(cylinder, 'length', length)
    _material(visual, color)
    return model

def _marking(world, name, x, y, sx, sy, color=YELLOW):
    """Visual-only floor marking: no collision, so it never enters the map."""
    model = _model(world, name, x, y, 0.006, static=True)
    link = _child(model, 'link', name=f'{name}_body')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    box = _child(geometry, 'box')
    _child(box, 'size', f'{sx} {sy} 0.01')
    _material(visual, color)
    return model

def _part(link,name,xyz,size,color,shape='box',collision=True,rpy=(0,0,0)):
    """The same primitive and pose feed rendering, physics, lidar and mapping."""
    pose=' '.join(map(str,[*xyz,*rpy]))
    for kind in (('collision','visual') if collision else ('visual',)):
        element=_child(link,kind,name=name+'_'+kind);_child(element,'pose',pose)
        geometry=_child(_child(element,'geometry'),shape)
        if shape=='box':_child(geometry,'size',' '.join(map(str,size)))
        elif shape=='cylinder':
            _child(geometry,'radius',size[0]);_child(geometry,'length',size[1])
        elif shape=='sphere':_child(geometry,'radius',size[0])
        if kind=='visual':_material(element,color)

def _assembly(world,name,x,y,z=0.,yaw=0.,static=True):
    model=_model(world,name,x,y,z,yaw,static);link=_child(model,'link',name=name+'_body')
    if not static:
        _child(link,'gravity','false');_inertial(link)
    return model,link

def _bench(world,name,x,y,sx,sy,yaw=0.):
    model,link=_assembly(world,name,x,y,yaw=yaw)
    _part(link,'worktop',(0,0,.86),(sx,sy,.08),WORKTOP)
    # Two end cupboards and an open knee space: no solid wall under the table.
    for side in (-1,1):
        cx=side*(sx/2-.28)
        _part(link,f'cupboard_{side}',(cx,0,.41),(.52,sy-.12,.80),WHITE)
        for row in range(3):
            _part(link,f'drawer_{side}_{row}',(cx,-sy/2+.045,.20+row*.23),(.47,.025,.20),(.72,.79,.79,1.),collision=False)
            _part(link,f'handle_{side}_{row}',(cx,-sy/2+.019,.20+row*.23),(.19,.025,.015),METAL,collision=False)
    _part(link,'rear_service_rail',(0,sy/2-.09,.47),(max(.1,sx-1.05),.10,.5),WHITE)
    return model

def _cabinet(world,name,x,y,sx,sy,height,yaw=0.):
    model,link=_assembly(world,name,x,y,yaw=yaw)
    _part(link,'case',(0,0,height/2),(sx,sy,height),CABINET)
    for side in (-1,1):
        _part(link,'door_'+str(side),(side*sx*.24,-sy/2-.006,height/2),(sx*.46,.015,height-.10),WHITE,collision=False)
        _part(link,'handle_'+str(side),(side*.055,-sy/2-.025,height*.55),(.018,.03,.18),METAL,collision=False)
    return model

def _instrument(world,name,key,x,y,z,index,yaw=0.):
    """Imported meshes retain metre/Z-up coordinates; no arbitrary rescaling."""
    if index is None:
        if key=='esco_efa5uduvw':
            model,link=_assembly(world,name,x,y,z,yaw)
            for n,xyz,size in [('left',(-.76,0,.7),(.06,.9,1.4)),('right',(.76,0,.7),(.06,.9,1.4)),
                               ('rear',(0,.43,.7),(1.55,.04,1.4)),('top',(0,0,1.39),(1.6,.9,.1)),
                               ('bottom',(0,0,.035),(1.6,.9,.07)),('sash',(0,-.43,.75),(1.42,.025,.75))]:
                _part(link,n,xyz,size,WHITE if n!='sash' else (.45,.67,.72,.35))
        else:
            sx,sy,sz=(.209,.46,.339) if key=='mt_xpr204e' else (.16,.27,.085)
            model,link=_assembly(world,name,x,y,z,yaw)
            _part(link,'body',(0,0,sz/2),(sx,sy,sz),WHITE)
        return
    from g1_nav.simulation.assets.lab_assets import CACHE
    data=index['assets'][key];model,link=_assembly(world,name,x,y,z,yaw)
    for i,coll in enumerate(data['collisions']):
        c=_child(link,'collision',name='proxy_'+str(i));_child(c,'pose',' '.join(map(str,coll['pose'])))
        shape=_child(_child(c,'geometry'),coll['shape'])
        for k,v in coll['dimensions'].items():_child(shape,k,v)
    for i,mesh in enumerate(data['visuals']):
        v=_child(link,'visual',name='instrument_'+str(i))
        _child(_child(_child(v,'geometry'),'mesh'),'uri',(CACHE/'converted'/mesh['file']).as_uri())
        _material(v,mesh['rgba'])

def _bottles(world,name,x,y,z):
    _,link=_assembly(world,name,x,y,z)
    for i in range(4):
        cx=(i-1.5)*.14
        _part(link,'bottle_'+str(i),(cx,0,.10),(.042,.2),(.45,.22,.08,1.),'cylinder')
        _part(link,'cap_'+str(i),(cx,0,.215),(.027,.03),(.2,.45,.58,1.),'cylinder')

def _chair(world, x=4., y=3.8, z=.45):
    # Preserve the existing movable chair's origin at z=.45.
    _,link=_assembly(world,'chair',x,y,z,static=False)
    _part(link,'seat',(0,0,0),(.46,.46,.055),(.13,.22,.28,1.))
    _part(link,'back',(-.22,0,.23),(.045,.46,.43),(.13,.22,.28,1.))
    for i,x in enumerate((-.18,.18)):
        for j,y in enumerate((-.18,.18)):_part(link,f'leg_{i}_{j}',(x,y,-.225),(.025,.40),METAL,'cylinder')

def _cart(world,x,y):
    _,link=_assembly(world,'cart',x,y,static=False)
    for i,z in enumerate((.16,.72)):_part(link,'shelf_'+str(i),(0,0,z),(.72,.46,.04),METAL)
    for i,x in enumerate((-.32,.32)):
        for j,y in enumerate((-.19,.19)):
            _part(link,f'post_{i}_{j}',(x,y,.44),(.018,.64),METAL,'cylinder')
            _part(link,f'wheel_{i}_{j}',(x,y,.07),(.05,.045),(.12,.13,.14,1.),'cylinder',rpy=(math.pi/2,0,0))

def _person(world, person, moving=True):
    name=person['name'];x,y=person['start']
    model,link=_assembly(world,name,x,y,static=False)
    if person.get('primitive'):
        size=person['size']
        _part(link,'proxy',(0,0,size[-1]/2),size,person['color'],person['primitive'])
    else:
        # Keep the ordinary/complex scenes' existing primitive lab workers.
        for side in (-1,1):
            _part(link,'leg_'+str(side),(0,side*.10,.37),(.075,.74),(.17,.23,.30,1.),'cylinder')
            _part(link,'arm_'+str(side),(0,side*.24,1.05),(.065,.52),WHITE,'cylinder')
        _part(link,'coat_lower',(0,0,.83),(.38,.34,.34),WHITE)
        _part(link,'coat_upper',(0,0,1.14),(.30,.36,.42),WHITE)
        _part(link,'head',(0,0,1.54),(.16,),(.82,.68,.58,1.),'sphere')
        _part(link,'badge',(.155,-.08,1.24),(.012,.085,.08),person['color'],collision=False)
        _part(link,'goggles',(.145,0,1.57),(.03,.22,.055),(.22,.46,.55,1.),collision=False)
    if moving:
        velocity=_child(model,'plugin',filename='ignition-gazebo-velocity-control-system',
                        name='gz::sim::systems::VelocityControl')
        _child(velocity,'topic',f'/simulation/{name}/cmd_vel')
        odometry=_child(model,'plugin',filename='ignition-gazebo-odometry-publisher-system',
                        name='gz::sim::systems::OdometryPublisher')
        for key,value in dict(odom_topic=f'/simulation/{name}/odometry',odom_frame='world',
                              robot_base_frame=name,dimensions=3,odom_publish_frequency=10).items():
            _child(odometry,key,value)
    return model

