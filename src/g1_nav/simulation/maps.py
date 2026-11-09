"""从静态场景几何生成地图，并计算场景校验值。"""
import math
import hashlib
import json
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from g1_nav.configuration.common import rotation_from_rpy

def pose_matrix(text):
    values = np.fromstring(text or '0 0 0 0 0 0', sep=' ')
    if len(values) != 6:
        raise ValueError('仿真场景 pose 需有 x y z roll pitch yaw 六个数')
    result = np.eye(4)
    result[:3, :3] = rotation_from_rpy(np.rad2deg(values[3:]))
    result[:3, 3] = values[:3]
    return result

def collision_projection(shape, transform, min_height, max_height):
    """Project the part intersecting the robot's height band, including tilt.

    Use SciPy's convex hull of clipped primitive vertices. Cylinder raster
    proxies are circumscribed 32-gons; they never understate the round surface.
    """
    from scipy.spatial import ConvexHull, QhullError
    import itertools
    box,cylinder,sphere=shape.find('box'),shape.find('cylinder'),shape.find('sphere')
    if sphere is not None:
        radius=float(sphere.findtext('radius'));z=transform[2,3]
        dz=max(min_height-z,z-max_height,0.)
        if dz>=radius:return None
        r=math.sqrt(radius*radius-dz*dz)/math.cos(math.pi/32)
        angles=np.linspace(0,2*math.pi,32,endpoint=False)
        points=np.column_stack([r*np.cos(angles),r*np.sin(angles)])+transform[:2,3]
    else:
        if box is not None:
            vertices=np.array(list(itertools.product((-1,1),repeat=3)),dtype=float)
            edges=[(i,j) for i in range(8) for j in range(i+1,8) if np.count_nonzero(vertices[i]!=vertices[j])==1]
            vertices*=np.fromstring(box.findtext('size'),sep=' ')/2
        elif cylinder is not None:
            r=float(cylinder.findtext('radius'))/math.cos(math.pi/32)
            h=float(cylinder.findtext('length'))/2
            angle=np.linspace(0,2*math.pi,32,endpoint=False)
            ring=np.column_stack([r*np.cos(angle),r*np.sin(angle)])
            vertices=np.concatenate([np.column_stack([ring,np.full(32,z)]) for z in (-h,h)])
            edges=[(i,(i+1)%32) for i in range(32)]+[(i+32,(i+1)%32+32) for i in range(32)]+[(i,i+32) for i in range(32)]
        else:raise ValueError('场景先验仅支持 box/cylinder/sphere 基础碰撞体')
        vertices=vertices@transform[:3,:3].T+transform[:3,3]
        points=[v for v in vertices if min_height-1e-9<=v[2]<=max_height+1e-9]
        for i,j in edges:
            a,b=vertices[i],vertices[j]
            if abs(b[2]-a[2])<1e-12:continue
            for height in (min_height,max_height):
                f=(height-a[2])/(b[2]-a[2])
                if 0<=f<=1:points.append(a+f*(b-a))
        if len(points)<3:return None
        points=np.asarray(points)[:,:2]
    try:return ConvexHull(points)
    except QhullError:return None

def scene_signature(world):
    """Visual colours, mesh cache paths and annotations cannot change a map."""
    data=[]
    for model in world.findall('model'):
        if model.findtext('static','false')!='true':continue
        for link in model.findall('link'):
            for coll in link.findall('collision'):
                data.append([model.findtext('pose','0 0 0 0 0 0'),link.findtext('pose','0 0 0 0 0 0'),
                             coll.findtext('pose','0 0 0 0 0 0'),ET.tostring(coll.find('geometry'),encoding='unicode')])
    return hashlib.sha256(json.dumps(data,separators=(',',':')).encode()).hexdigest()

def make_map(world, folder, scene, hardware):
    """Static collision geometry only; test its small pixel ROI, not the whole map."""
    settings=hardware['static_map'];resolution=float(settings['resolution'])
    padding=max(.15,float(settings['padding']));scene_origin=scene.get('origin',[0.,0.])
    origin=[scene_origin[0]-padding,scene_origin[1]-padding,0.]
    width=math.ceil((scene['width']+2*padding)/resolution);height=math.ceil((scene['height']+2*padding)/resolution)
    occupied=np.zeros((height,width),dtype=bool)
    for model in world.findall('model'):
        if model.findtext('static','false')!='true' or model.get('name')=='floor':continue
        for link in model.findall('link'):
            frame=pose_matrix(model.findtext('pose'))@pose_matrix(link.findtext('pose'))
            for coll in link.findall('collision'):
                hull=collision_projection(coll.find('geometry'),frame@pose_matrix(coll.findtext('pose')),
                                          settings['min_height'],settings['max_height'])
                if hull is None:continue
                low=np.ceil((hull.points.min(axis=0)-origin[:2])/resolution-.5-1e-8).astype(int)
                high=np.floor((hull.points.max(axis=0)-origin[:2])/resolution-.5+1e-8).astype(int)+1
                x0,y0=np.maximum(low,0);x1,y1=np.minimum(high,[width,height])
                if x0>=x1 or y0>=y1:continue
                xx,yy=np.meshgrid(origin[0]+(np.arange(x0,x1)+.5)*resolution,
                                 origin[1]+(np.arange(y0,y1)+.5)*resolution)
                inside=np.ones(xx.shape,dtype=bool)
                for a,b,c in hull.equations:inside &= a*xx+b*yy+c<=1e-8
                occupied[y0:y1,x0:x1] |= inside
    image=np.where(occupied[::-1],0,254).astype('u1')
    folder.mkdir(parents=True,exist_ok=True)
    (folder/'map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+image.tobytes())
    (folder/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=resolution,
        origin=origin,negate=0,occupied_thresh=.65,free_thresh=.196)))

def make_localization_map(world, folder, hardware):
    """Sample static CAD surfaces as a PCD prior; no dynamic person/chair truth.

    GICP runs against simulated sensor measurements. This prior is still ideal
    geometry, not a SLAM reconstruction, so its map errors differ from hardware.
    """
    spacing = .08
    clouds = []
    def grid(a, b):
        u, v = np.meshgrid(a, b, indexing='ij')
        return u.ravel(), v.ravel()
    for model in world.findall('model'):
        if model.findtext('static', 'false') != 'true':
            continue
        model_pose = pose_matrix(model.findtext('pose'))
        for link in model.findall('link'):
            link_pose = model_pose @ pose_matrix(link.findtext('pose'))
            for collision in link.findall('collision'):
                transform = link_pose @ pose_matrix(collision.findtext('pose'))
                shape = collision.find('geometry')
                box, cylinder, sphere = shape.find('box'), shape.find('cylinder'), shape.find('sphere')
                parts = []
                if box is not None:
                    size = np.fromstring(box.findtext('size'), sep=' ')
                    axes = [np.linspace(-d/2, d/2, max(2, math.ceil(d/spacing)+1)) for d in size]
                    for fixed in range(3):
                        free = [i for i in range(3) if i != fixed]
                        a, b = grid(axes[free[0]], axes[free[1]])
                        for sign in (-1., 1.):
                            points = np.empty((len(a), 3))
                            points[:, free[0]], points[:, free[1]] = a, b
                            points[:, fixed] = sign*size[fixed]/2
                            parts.append(points)
                elif cylinder is not None:
                    r, height = float(cylinder.findtext('radius')), float(cylinder.findtext('length'))
                    angle, z = grid(np.linspace(0, 2*math.pi, max(12, math.ceil(2*math.pi*r/spacing)), endpoint=False),
                                    np.linspace(-height/2, height/2, max(2, math.ceil(height/spacing)+1)))
                    parts.append(np.column_stack([r*np.cos(angle), r*np.sin(angle), z]))
                    a, b = grid(np.linspace(-r, r, max(2, math.ceil(2*r/spacing)+1)),
                                np.linspace(-r, r, max(2, math.ceil(2*r/spacing)+1)))
                    mask = a*a+b*b <= r*r
                    for sign in (-1., 1.):
                        parts.append(np.column_stack([a[mask], b[mask], np.full(mask.sum(), sign*height/2)]))
                elif sphere is not None:
                    radius=float(sphere.findtext('radius'))
                    angle,latitude=grid(np.linspace(0,2*math.pi,max(12,math.ceil(2*math.pi*radius/spacing)),endpoint=False),
                                        np.linspace(-math.pi/2,math.pi/2,max(6,math.ceil(math.pi*radius/spacing))))
                    parts.append(np.column_stack([radius*np.cos(latitude)*np.cos(angle),
                        radius*np.cos(latitude)*np.sin(angle),radius*np.sin(latitude)]))
                if parts:
                    points = np.concatenate(parts) @ transform[:3, :3].T + transform[:3, 3]
                    # Keep high fixed structures in the prior, with the same
                    # scan-height selection applied later by real GICP code.
                    points = points[(points[:, 2] >= .08) &
                                    (points[:, 2] <= max(3., hardware['gicp']['max_height']))]
                    if len(points): clouds.append(points)
    if not clouds:
        raise ValueError('仿真静态场景没有可用于 GICP 的三维表面')
    points = np.concatenate(clouds)
    _, indices = np.unique(np.round(points/.02).astype('i4'), axis=0, return_index=True)
    points = points[indices].astype('<f4')
    header = (f'# static scene prior; not a SLAM map\nVERSION .7\nFIELDS x y z\nSIZE 4 4 4\n'
              f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(points)}\nDATA binary\n')
    (folder/'map.pcd').write_bytes(header.encode()+points.tobytes())

