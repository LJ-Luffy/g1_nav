#!/usr/bin/env python3
"""Measured laboratory layout and scanner-map export, shared by both engines.

The simulation uses complete furniture models, never scan voxels. The real
localization map retains measured surfaces, never synthetic furniture points.
"""
from g1_nav.paths import ROOT
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from matplotlib.path import Path as Polygon

SOURCE = ROOT/'maps/305/305.pcd'
LAYOUT = ROOT/'maps/305/layout.yaml'

def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):h.update(block)
    return h.hexdigest()


def read_pcd(path):
    """Memory-map binary scalar XYZ/RGB records, validating the byte count."""
    header = {}
    with Path(path).open('rb') as stream:
        for _ in range(64):
            line=stream.readline().decode('ascii').strip()
            if not line or line.startswith('#'):continue
            key,*values=line.split();header[key]=values
            if key=='DATA':break
        else:raise ValueError('PCD header is incomplete')
        offset=stream.tell()
    if header.get('DATA')!=['binary'] or header.get('COUNT')!=['1']*len(header['FIELDS']):
        raise ValueError('Import requires binary PCD with scalar x/y/z/rgb fields')
    formats={('F',4):'<f4',('F',8):'<f8',('U',4):'<u4',('I',4):'<i4'}
    dtype=np.dtype([(field,formats[(kind,int(size))]) for field,kind,size in
                    zip(header['FIELDS'],header['TYPE'],header['SIZE'])])
    count=int(header['POINTS'][0])
    if Path(path).stat().st_size-offset!=count*dtype.itemsize:
        raise ValueError('PCD payload byte count does not match its header')
    if not all(k in dtype.names for k in ('x','y','z','rgb')):
        raise ValueError('Measured colour scene needs x/y/z/rgb fields')
    return np.memmap(path,mode='r',offset=offset,dtype=dtype,shape=(count,))


def load_manifest():
    """Human-editable layout; no runtime dependency on the original huge scan."""
    return yaml.safe_load(LAYOUT.read_text())


def scene_definition():
    from g1_nav.simulation.scenes.pedestrian_routes import people_305
    data=load_manifest(); scene=data['scene']
    return dict(name='305', label='305实测布局实验室', **{k:scene[k] for k in
        ('width','height','start','view_center','origin')}, map_width=round((scene['width']+2)/.05),
        map_height=round((scene['height']+2)/.05), map_name='simulation_305',people=people_305(),stations=[],
        measured_dimensions=dict(data['measurements']['clear_dimensions']),
        dimension_basis='PCD原始尺度，未用卷尺独立核验；实验室为非矩形')


def source_transform(layout):
    frame=layout['frame']; n=np.array(frame['floor_normal'],float);n/=np.linalg.norm(n)
    axis=np.cross(n,[0.,0.,1.]); length=np.linalg.norm(axis)
    level=Rotation.from_rotvec(axis/length*math.atan2(length,n[2])).as_matrix() if length>1e-10 else np.eye(3)
    yaw=Rotation.from_euler('z',frame['yaw_deg'],degrees=True).as_matrix()
    transform=np.eye(4);transform[:3,:3]=yaw@level
    transform[:3,3]=np.r_[frame['translation_xy'],frame['floor_offset']]
    return transform


def in_bounds(xy, bounds, margin=0.):
    x0,y0,x1,y1=bounds
    return (xy[:,0]>=x0-margin)&(xy[:,0]<=x1+margin)&(xy[:,1]>=y0-margin)&(xy[:,1]<=y1+margin)


def geometry_numbers(values):
    """Stable SDF numbers: BLAS roundoff must not invalidate a saved map."""
    return ' '.join(f'{round(float(value),9)+0.0:.9f}' for value in values)


def permitted_points(points,layout):
    """Crop to requested lab/corridor; remove only the explicitly identified props."""
    xy=points[:,:2]
    region=Polygon(layout['scene']['room']).contains_points(xy,radius=.35)
    region|=Polygon(layout['scene']['corridor']).contains_points(xy,radius=.35)
    for bounds in layout['cleanup']['mobile_robots']:
        region &= ~(in_bounds(xy,bounds)&(points[:,2]>.06))
    for bounds in layout['cleanup']['confirmed_empty']:
        # A confirmed clear walking area does not erase ceiling/upper structures.
        region &= ~(in_bounds(xy,bounds)&(points[:,2]>.06)&
                    (points[:,2]<=layout['cleanup'].get('confirmed_empty_max_height',1.7)))
    return region&(points[:,2]>=-.06)&(points[:,2]<=3.2)


def _wall(world,name,a,b,height=2.8,thickness=.14):
    from g1_nav.simulation.scenes.lab_scene import _box,WALL
    a,b=np.array(a),np.array(b);mid=(a+b)/2;delta=b-a
    if np.linalg.norm(delta)<.01:return
    _box(world,name,*mid,height/2,float(np.linalg.norm(delta)),thickness,height,WALL,
         yaw=math.atan2(delta[1],delta[0]))


def _bench(world,item):
    """Surveyed closed-base lab cabinet with a measured countertop envelope."""
    from g1_nav.simulation.scenes.lab_scene import _assembly,_part,WORKTOP,WHITE,METAL
    x0,y0,x1,y1=item['bounds'];sx,sy=x1-x0,y1-y0
    _,link=_assembly(world,'bench_'+item['name'],(x0+x1)/2,(y0+y1)/2)
    top=item.get('tabletop_z',.9);plinth=.09;body_top=top-.08;body_height=body_top-plinth
    _part(link,'countertop',(0,0,top-.04),(sx,sy,.08),WORKTOP)
    # Low elevations contain continuous panels, not four isolated leg returns.
    # Three solid proxies cover the cabinet; door seams/handles are visual detail.
    _part(link,'cabinet_body',(0,0,plinth+body_height/2),(sx-.08,sy-.08,body_height),WHITE)
    _part(link,'recessed_plinth',(0,0,plinth/2),(sx-.18,sy-.18,plinth),(.20,.24,.24,1.))
    count=max(2,math.ceil((sx-.12)/.65));pitch=(sx-.12)/count;drawer=.15
    lower_height=body_height-drawer-.016
    for side in (-1,1):
        y=side*(sy/2-.034)
        for i in range(count):
            x=-sx/2+.06+pitch*(i+.5)
            _part(link,f'door_{side}_{i}',(x,y,plinth+lower_height/2),
                  (pitch-.008,.018,lower_height),(.87,.90,.88,1.),collision=False)
            _part(link,f'drawer_{side}_{i}',(x,y,body_top-drawer/2),
                  (pitch-.008,.018,drawer-.008),(.90,.92,.90,1.),collision=False)
            for label,z in [('door',plinth+lower_height-.065),('drawer',body_top-drawer/2)]:
                _part(link,f'{label}_handle_{side}_{i}',(x,side*(sy/2-.012),z),
                      (min(.14,pitch*.45),.026,.018),METAL,collision=False)
    for side in (-1,1):
        _part(link,'green_edge_'+str(side),(0,side*(sy/2-.024),top-.065),
              (sx,.04,.045),(.58,.72,.60,1.),collision=False)


def _measured_asset(world,item,index):
    """Fit a labelled shape analogue to its surveyed envelope, not to a guessed brand."""
    from g1_nav.simulation.scenes.lab_scene import _assembly,_part,_child,_material,WHITE
    from g1_nav.simulation.assets.lab_assets import CACHE
    low=np.array(item['bounds'][:3]);high=np.array(item['bounds'][3:]);extent=high-low
    yaw=math.radians(item.get('yaw_deg',0));center=(low+high)/2
    _,link=_assembly(world,item['name'],center[0],center[1],low[2],yaw)
    local_extent=np.abs(Rotation.from_euler('z',yaw).as_matrix().T)@extent
    if index is None:
        _part(link,'missing_mesh_shape',(0,0,extent[2]/2),local_extent,WHITE)
        return
    asset=index['assets'][item['kind']];bounds=np.array(asset['bounds']);size=bounds[1]-bounds[0]
    scale=local_extent/size;offset=-np.r_[(bounds[0,:2]+bounds[1,:2])/2,bounds[0,2]]*scale
    for i,coll in enumerate(asset['collisions']):
        c=_child(link,'collision',name='proxy_'+str(i));pose=np.array(coll['pose'],float)
        pose[:3]=pose[:3]*scale+offset;dims=coll['dimensions']
        axes=np.diag(scale)@Rotation.from_euler('xyz',pose[3:]).as_matrix()
        u,_,v=np.linalg.svd(axes);rotation=u@v
        shape=_child(_child(c,'geometry'),coll['shape'])
        if coll['shape']=='box':
            # Non-uniform scale acts in the asset frame, not each rotated
            # primitive's local axes. Bound all transformed vertices exactly.
            size=np.abs(rotation.T@axes)@np.fromstring(dims['size'],sep=' ')
            _child(shape,'size',geometry_numbers(size))
        elif coll['shape']=='cylinder':
            z=axes[:,2]/np.linalg.norm(axes[:,2]);x=axes[:,0]-z*(z@axes[:,0]);x/=np.linalg.norm(x)
            rotation=np.column_stack([x,np.cross(z,x),z]);radial=axes[:,:2]-z[:,None]*(z@axes[:,:2])[None,:]
            radius=float(dims['radius'])*np.linalg.svd(radial,compute_uv=False)[0]
            length=float(dims['length'])*np.linalg.norm(axes[:,2])+2*float(dims['radius'])*np.linalg.norm(z@axes[:,:2])
            _child(shape,'radius',geometry_numbers([radius]));_child(shape,'length',geometry_numbers([length]))
        else:_child(shape,'radius',geometry_numbers([float(dims['radius'])*max(scale)]))
        # Euler angles may be singular at a right angle, but the rotation is valid.
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore',UserWarning);pose[3:]=Rotation.from_matrix(rotation).as_euler('xyz')
        _child(c,'pose',geometry_numbers(pose))
    for i,mesh in enumerate(asset['visuals']):
        v=_child(link,'visual',name='mesh_'+str(i));_child(v,'pose',' '.join(map(str,[*offset,0,0,0])))
        geometry=_child(_child(v,'geometry'),'mesh');_child(geometry,'uri',(CACHE/'converted'/mesh['file']).as_uri())
        _child(geometry,'scale',' '.join(map(str,scale)))
        color=mesh['rgba']
        if item['kind']=='ur5e' and color[2]-color[0]>.15:color=[.84,.86,.85,1.]
        _material(v,color)


def _workcell(world,item):
    from g1_nav.simulation.scenes.lab_scene import _assembly,_part,WHITE,METAL,WORKTOP
    a=np.array(item['bounds'][:3]);b=np.array(item['bounds'][3:]);size=b-a;mid=(a+b)/2
    yaw=math.radians(item.get('yaw_deg',0))
    _,link=_assembly(world,item['name'],*mid,yaw)
    sx,sy,sz=np.abs(Rotation.from_euler('z',yaw).as_matrix().T)@size
    for x in (-sx/2+.025,sx/2-.025):
        for y in (-sy/2+.025,sy/2-.025):
            _part(link,f'post_{x}_{y}',(x,y,0),(.035,.035,sz),WHITE)
    for z in (-sz/2+.02,sz/2-.02):
        for y in (-sy/2+.025,sy/2-.025):_part(link,f'rail_{z}_{y}',(0,y,z),(sx,.04,.04),WHITE)
        for x in (-sx/2+.025,sx/2-.025):_part(link,f'edge_{z}_{x}',(x,0,z),(.04,sy,.04),WHITE)
    _part(link,'floor',(0,0,-sz/2+.012),(sx,sy,.024),(.63,.68,.70,1.))
    _part(link,'rear_panel',(0,sy/2-.012,0),(sx-.05,.015,sz-.06),(.56,.76,.78,.16))
    for x in (-sx/2+.012,sx/2-.012):
        _part(link,'side_glass_'+str(x),(x,0,0),(.014,sy-.05,sz-.08),(.56,.76,.78,.15))
    if item['kind']=='glovebox':
        _part(link,'front_glass',(0,-sy/2+.015,0),(sx-.06,.014,sz-.08),(.31,.49,.53,.22))
        for x in (-sx*.22,sx*.22):
            _part(link,'glove_port_'+str(x),(x,-sy/2-.015,-.05),(.13,.05),(.13,.16,.17,1.),'cylinder',rpy=(math.pi/2,0,0))
        return
    # Instrument front panels and sample racks visible in the scan's automation bays.
    count=max(2,round(sx/.42));width=min(.28,sx/count-.06)
    for i,x in enumerate(np.linspace(-sx/2+.23,sx/2-.23,count)):
        z=-sz/2+.19;variant=(i+item.get('variant',0))%4
        height=.25+variant*.045
        _part(link,'pump_'+str(i),(x,.07,z),(width,sy*.48,height),WHITE)
        _part(link,'lcd_'+str(i),(x,-sy*.18-.006,z+.025),(width*.65,.012,.075),(.08,.37,.51,1.),collision=False)
        _part(link,'key_'+str(i),(x+width*.3,-sy*.18-.02,z-.05),(.035,.035,.025),METAL,'cylinder',collision=False,rpy=(math.pi/2,0,0))
        if variant in (0,2):
            _part(link,'reaction_vessel_'+str(i),(x,0,z+height/2+.10),(.05,.18),(.50,.69,.71,.30),'cylinder')
            _part(link,'vessel_cap_'+str(i),(x,0,z+height/2+.20),(.055,.025),(.18,.24,.28,1.),'cylinder')
    _part(link,'upper_sensor_rail',(0,.02,sz/2-.12),(sx-.12,.07,.05),METAL)


def _glass_portal(world,door,height):
    from g1_nav.simulation.scenes.lab_scene import _assembly,_part,_box,WHITE,METAL
    x,y,width,top=door['x'],door['y'],door['width'],door['height'];frame=door['frame_width']
    _,link=_assembly(world,door['name'],x,y)
    for side in (-1,1):
        _part(link,'jamb_'+str(side),(side*(width/2-frame/2),0,top/2),(frame,.24,top),WHITE)
    _part(link,'header',(0,0,top-frame/2),(width,.24,frame),WHITE)
    _part(link,'upper_wall',(0,0,(height+top)/2),(width,.6,height-top),(.83,.87,.86,1.))
    leaf=(width-2*frame)/2
    for i,side in enumerate((-1,1)):
        # Door leaf dimensions are invariant. Its open state is separate from the measured jamb spacing.
        angle=math.radians(door['leaf_angles_deg'][i]);hinge=x+side*(width/2-frame)
        cy=y+math.sin(angle)*leaf/2;cx=hinge-side*math.cos(angle)*leaf/2
        _,panel=_assembly(world,door['name']+'_leaf_'+str(i),cx,cy,0,-side*angle)
        _part(panel,'glass',(0,0,(top-frame)/2),(leaf-.05,.016,top-frame-.08),(.55,.76,.79,.18))
        for k,dx in enumerate((-leaf/2+.02,leaf/2-.02)):
            _part(panel,'stile_'+str(k),(dx,0,(top-frame)/2),(.04,.05,top-frame),METAL)
        for z in (.03,top-frame-.03):_part(panel,'edge_'+str(z),(0,0,z),(leaf,.05,.05),METAL)
        _part(panel,'pull_handle',(side*(leaf/2-.12),-.06,1.0),(.025,.035,.42),METAL,'cylinder')


def _observation_window(world,item,height):
    from g1_nav.simulation.scenes.lab_scene import _assembly,_part,_child,_material,WHITE,METAL
    from g1_nav.simulation.assets.lab_assets import CACHE
    x0,z0,x1,z1=item['bounds'];y=item['y'];width=x1-x0;mid=(x0+x1)/2;c=item['chamfer']
    _,link=_assembly(world,item['name'],mid,y)
    _part(link,'sill_wall',(0,0,z0/2),(width,.6,z0),(.84,.89,.86,1.))
    _part(link,'upper_wall',(0,0,(height+z1)/2),(width,.6,height-z1),(.84,.89,.86,1.))
    _part(link,'observation_glass',(0,0,(z0+z1)/2),(width,.014,z1-z0),(.45,.67,.72,.17))
    for side in (-1,1):
        _part(link,'vertical_frame_'+str(side),(side*(width/2-.025),0,(z0+z1-c)/2),(.045,.08,z1-z0-c),METAL)
        _part(link,'chamfer_frame_'+str(side),(side*(width/2-c/2),0,z1-c/2),(c*math.sqrt(2),.08,.045),METAL,rpy=(0,side*math.pi/4,0))
        # Six-vertex wall wedge reproduces the surveyed clipped window corner.
        # The window pane already closes this area physically; this is its wall finish.
        folder=CACHE/'procedural';folder.mkdir(exist_ok=True)
        file=folder/f'window_corner_{c:g}_{side}.obj'
        points=[(0,-.3,-c),(0,-.3,0),(-side*c,-.3,0),(0,.3,-c),(0,.3,0),(-side*c,.3,0)]
        faces=[(1,2,3),(4,6,5),(1,4,5),(1,5,2),(2,5,6),(2,6,3),(3,6,4),(3,4,1)]
        if not file.exists():file.write_text(''.join('v %g %g %g\n'%v for v in points)+''.join('f %d %d %d\n'%f for f in faces))
        visual=_child(link,'visual',name='chamfer_wall_'+str(side));_child(visual,'pose',f'{side*width/2} 0 {z1} 0 0 0')
        _child(_child(_child(visual,'geometry'),'mesh'),'uri',file.as_uri());_material(visual,(.84,.89,.86,1.))
    _part(link,'top_frame',(0,0,z1),(width-2*c,.08,.045),METAL)
    _part(link,'bottom_frame',(0,0,z0),(width,.08,.05),METAL)
    _part(link,'viewing_ledge',(0,-.13,z0-.025),(width,.45,.05),(.31,.39,.35,1.))


def add_scene(world,assets=None):
    """Surveyed architecture and equipment; one model for physics and both engines."""
    from g1_nav.simulation.scenes.lab_scene import _box,_assembly,_part,_cabinet,WHITE,METAL
    data=load_manifest();room=data['scene']['room'];height=data['scene']['wall_height']
    partition=data['scene'].get('front_partition_height',height)
    # Portal and viewing-window segments occupy measured positions along the corridor wall.
    openings=sorted([(d['x']-d['width']/2,d['x']+d['width']/2,'door',d) for d in data['doors']]+
                    [(w['bounds'][0],w['bounds'][2],'window',w) for w in data['windows']])
    previous=room[0][0]
    for i,(lo,hi,kind,item) in enumerate(openings):
        if lo>previous:_wall(world,'south_wall_'+str(i),(previous,4.65),(lo,4.65),partition,.6)
        (_glass_portal if kind=='door' else _observation_window)(world,item,partition);previous=hi
    if previous<room[1][0]:_wall(world,'south_wall_end',(previous,4.65),(room[1][0],4.65),partition,.6)
    for i in range(1,len(room)):
        a,b=np.array(room[i]),np.array(room[(i+1)%len(room)]);v=b-a
        side='east' if min(a[0],b[0])>20. else 'north' if min(a[1],b[1])>11.9 else 'west'
        name=side+'_wall_'+str(i)
        # Survey coordinates are the visible INNER face. Put thickness outward.
        shift=np.array([v[1],-v[0]])/np.linalg.norm(v)*.07
        _wall(world,name,a+shift,b+shift,height)
    corridor=data['scene']['corridor']
    _wall(world,'corridor_outer_wall',np.array(corridor[0])+[0,-.07],np.array(corridor[1])+[0,-.07],height)
    _wall(world,'corridor_end_west',np.array(corridor[0])+[-.07,0],np.array(corridor[3])+[-.07,0],height)
    _wall(world,'corridor_end_east',np.array(corridor[1])+[.07,0],np.array(corridor[2])+[.07,0],height)
    # Roof remains physically observable; translucent display keeps the interior inspectable.
    low=np.min(np.r_[room,corridor],axis=0);high=np.max(np.r_[room,corridor],axis=0);mid=(low+high)/2
    _box(world,'survey_ceiling',*mid,height+.025,*(high-low),.05,(.90,.92,.92,.04))
    for bench in data['benches']:_bench(world,bench)
    for item in data['wall_furniture']:
        a,b,c,d=item['bounds']
        if item['type']=='bench':_bench(world,item)
        elif item['type']=='instrument_racks':
            # Distinct stacked cabinets along the east wall follow the elevation's bay divisions.
            for i,(lo,hi) in enumerate(zip([b,7.9,9.1,10.3],[7.9,9.1,10.3,d])):
                _cabinet(world,item['name']+'_'+str(i),(a+c)/2,(lo+hi)/2,hi-lo,c-a,item['height'],yaw=-math.pi/2)
        else:
            yaw=math.radians(item.get('yaw_deg',0))
            width,depth=np.abs(Rotation.from_euler('z',yaw).as_matrix()[:2,:2].T)@np.array([c-a,d-b])
            _cabinet(world,item['name'],(a+c)/2,(b+d)/2,width,depth,item['height'],yaw=yaw)
    for item in data['equipment']:
        if item['kind'] in ('workcell','glovebox'):_workcell(world,item)
        else:_measured_asset(world,item,assets)
    # Overhead decorative light frames are omitted; the structural ceiling stays.


def write_pcd(path,points):
    points=np.asarray(points,dtype='<f4')
    header=(f'# measured scanner localization surfaces\nVERSION .7\nFIELDS x y z\nSIZE 4 4 4\n'
        f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n')
    path.write_bytes(header.encode()+points.tobytes())


def build(source=SOURCE,destination=None):
    """Produce a measured XYZ localization map and edited 2D occupancy, atomically."""
    destination=ROOT/'maps/305' if destination is None else Path(destination)
    layout=load_manifest()
    if digest(source)!=layout['source_sha256']:raise ValueError('原始PCD已改变，先核对layout.yaml中的测量与清理区域')
    raw=read_pcd(source);transform=source_transform(layout);parts=[];ground=[]
    for start in range(0,len(raw),500000):
        section=raw[start:start+500000]
        xyz=np.column_stack([section[k] for k in ('x','y','z')])@transform[:3,:3].T+transform[:3,3]
        xyz=xyz[np.isfinite(xyz).all(axis=1)];xyz=xyz[permitted_points(xyz,layout)]
        ground.append(xyz[np.abs(xyz[:,2])<.04,:2]);parts.append(xyz[xyz[:,2]>=.08])
    points=np.concatenate(parts);_,index=np.unique(np.floor(points/.025).astype('i4'),axis=0,return_index=True)
    points=points[index];distance=cKDTree(points).query(points,k=4,workers=1)[0][:,-1]
    points=points[distance<.13]  # isolated returns, not a cell-area eraser
    settings=layout['cleanup'];res=settings['resolution'];origin=np.min(np.r_[layout['scene']['room'],layout['scene']['corridor']],axis=0)-.3
    high=np.max(np.r_[layout['scene']['room'],layout['scene']['corridor']],axis=0)+.3
    w,h=np.ceil((high-origin)/res).astype(int)
    yy,xx=np.indices((h,w));xy=np.column_stack([origin[0]+(xx.ravel()+.5)*res,origin[1]+(yy.ravel()+.5)*res])
    known=Polygon(layout['scene']['room']).contains_points(xy)
    # Corridor free evidence comes from the measured floor, not unscanned exterior.
    floor=np.concatenate(ground);ids=np.floor((floor-origin)/res).astype(int)
    evidence=np.zeros((h,w),bool);valid=(ids[:,0]>=0)&(ids[:,0]<w)&(ids[:,1]>=0)&(ids[:,1]<h)
    evidence[ids[valid,1],ids[valid,0]]=True;evidence=ndimage.binary_closing(evidence,iterations=3)
    known|=Polygon(layout['scene']['corridor']).contains_points(xy)&ndimage.binary_dilation(evidence,iterations=3).ravel()
    obstacles=points[(points[:,2]>=settings['min_height'])&(points[:,2]<=settings['max_height'])]
    ids=np.floor((obstacles[:,:2]-origin)/res).astype(int);valid=(ids[:,0]>=0)&(ids[:,0]<w)&(ids[:,1]>=0)&(ids[:,1]<h)
    counts=np.zeros((h,w),int);np.add.at(counts,(ids[valid,1],ids[valid,0]),1)
    occupied=counts>=2
    # Fill table surfaces to their measured outline, including the user-confirmed missing tables.
    for item in layout['benches']+layout['wall_furniture']:
        occupied|=in_bounds(xy,item['bounds']).reshape(h,w)
    # Glass has sparse lidar returns but remains a real, permanent wall.
    wall=in_bounds(xy,[layout['scene']['room'][0][0],4.35,layout['scene']['room'][1][0],4.95])
    for door in layout['doors']:
        half=door['width']/2-door['frame_width']
        wall&=~in_bounds(xy,[door['x']-half,4.3,door['x']+half,5.02])
    polygon=np.asarray(layout['scene']['room'])
    for a,b in zip(polygon[1:],np.r_[polygon[2:],polygon[:1]]):
        v=b-a;t=((xy-a)@v)/(v@v)
        signed=(v[0]*(xy[:,1]-a[1])-v[1]*(xy[:,0]-a[0]))/np.linalg.norm(v)
        # These measured lines are the room-side faces, so thickness is outside.
        wall|=(t>=0)&(t<=1)&(signed>=-.14)&(signed<=0)
    occupied|=wall.reshape(h,w)
    # Doors are movable. The user confirmed their open state: the static 2-D
    # map keeps the doorway clear instead of freezing a scanned glass leaf
    # across it. Live observations still detect a door that is actually closed.
    for door in layout['doors']:
        half=door['width']/2-door['frame_width']
        portal=in_bounds(xy,[door['x']-half,4.30,door['x']+half,5.02])
        occupied[portal.reshape(h,w)]=False;known|=portal
        for side in (-1,1):
            hinge=door['x']+side*half
            leaf=in_bounds(xy,[hinge-.025,door['y'],hinge+.025,door['y']+half])
            occupied|=leaf.reshape(h,w)
    free_confirmed=np.zeros(len(xy),bool)
    for bounds in settings['confirmed_empty']:free_confirmed|=in_bounds(xy,bounds)
    occupied[free_confirmed.reshape(h,w)]=False;known|=free_confirmed
    image=np.full((h,w),205,dtype='u1');image[known.reshape(h,w)]=254;image[occupied]=0
    _,index=np.unique(np.floor(points/settings['localization_voxel']).astype('i4'),axis=0,return_index=True)
    points=points[index];points=points[(points[:,2]>=.15)&(points[:,2]<=3.0)]
    with tempfile.TemporaryDirectory(prefix='.survey-',dir=destination) as tmp:
        tmp=Path(tmp);write_pcd(tmp/'map.pcd',points)
        (tmp/'map.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode()+image[::-1].tobytes())
        (tmp/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=res,origin=[*map(float,origin),0.],
            negate=0,occupied_thresh=.65,free_thresh=.196)))
        metadata=dict(source=layout['source'],source_sha256=digest(source),source_points=len(raw),
            layout_sha256=digest(LAYOUT),source_to_map=transform.tolist(),localization_points=len(points),
            map_type='scanner_survey_with_explicit_2d_edits',db_required=False,
            cleanup=settings,completed_2d_benches=[b['name'] for b in layout['benches'] if b['completed']],
            measurements=layout.get('measurements',{}),
            door_policy='user-confirmed inward-open leaves; live costmap checks actual door state',
            localization_uses_measured_points_only=True,
            files_sha256={n:digest(tmp/n) for n in ('map.pcd','map.pgm','map.yaml')})
        (tmp/'map_metadata.json').write_text(json.dumps(metadata,indent=2,ensure_ascii=False))
        for name in ('map.pcd','map.pgm','map.yaml','map_metadata.json'):
            (tmp/name).replace(destination/name)
    print(f'305导航地图：{destination}；定位点{len(points)}；原始PCD保持不变',flush=True)
    return metadata


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='导出305实扫导航地图；仿真布局由layout.yaml独立提供')
    parser.parse_args();build()


