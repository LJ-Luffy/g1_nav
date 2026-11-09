"""原始扫描的坐标整理、点云清理与地图导出。"""
import argparse
import hashlib
import json
import math
import tempfile
from pathlib import Path
import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from matplotlib.path import Path as Polygon
from g1_nav.paths import ROOT
from g1_nav.simulation.scenes.scene import load_layout
SOURCE = ROOT / 'maps/305/305.pcd'
LAYOUT = ROOT / 'config/scenes/305.yaml'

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

def write_pcd(path,points):
    points=np.asarray(points,dtype='<f4')
    header=(f'# measured scanner localization surfaces\nVERSION .7\nFIELDS x y z\nSIZE 4 4 4\n'
        f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n')
    path.write_bytes(header.encode()+points.tobytes())

def build(source=SOURCE,destination=None):
    """Produce a measured XYZ localization map and edited 2D occupancy, atomically."""
    destination=ROOT/'maps/305' if destination is None else Path(destination)
    layout=load_layout('305')
    if digest(source)!=layout['source_sha256']:raise ValueError('原始PCD已改变，先核对config/scenes/305.yaml中的测量与清理区域')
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

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description='导出305实扫导航地图；布局见config/scenes/305.yaml')
    parser.parse_args();build()
