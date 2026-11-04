#!/usr/bin/env python3
"""Pinned chemistry instruments, converted once; no downloads during simulation.

GLB import/export uses trimesh. The source URDF's primitive collision proxies
are retained at zero joint positions; its executable instrument runtimes are
not installed. Assets stay outside the repository and carry their own licence.
"""
from g1_nav.paths import APP
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request
import venv
import warnings
import xml.etree.ElementTree as ET

CACHE=Path.home()/'.cache/g1_nav/lab_assets'
MANIFEST=APP / 'simulation/assets/lab_assets.json'
FORMAT=4


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def manifest():
    return json.loads(MANIFEST.read_text())


def available(mode='auto'):
    if mode not in ('auto','builtin','chemlab'):
        raise ValueError('assets 只能为 auto/builtin/chemlab')
    if mode=='builtin':return None
    path=CACHE/'converted/index.json'
    if not path.is_file():
        if mode=='chemlab':raise ValueError('先运行 bash scripts/start.sh simulation assets 安装化学仪器模型')
        return None
    index=json.loads(path.read_text())
    if index.get('format')!=FORMAT or index.get('manifest_sha256')!=digest(MANIFEST):
        raise ValueError('化学仪器缓存版本不匹配，请重新运行 simulation assets')
    for asset in index['assets'].values():
        for mesh in asset['visuals']:
            file=CACHE/'converted'/mesh['file']
            if not file.is_file() or digest(file)!=mesh['sha256']:
                raise ValueError('化学仪器网格损坏，请重新运行 simulation assets')
    return index


def convert(source, destination):
    """Bake GLB node transforms and batch meshes by colour, not per screw."""
    import numpy as np
    import trimesh
    from scipy.spatial.transform import Rotation
    spec=manifest();assets={}
    def transform(origin):
        result=np.eye(4)
        if origin is not None:
            result[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
            result[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
        return result
    for key,info in spec['assets'].items():
        scene=trimesh.load(source/key/'model.glb',force='scene')
        # Some GLBs keep glTF's Y-up frame while their URDF proxies are Z-up.
        # Others already bake Z-up into the vertices. Normalize only the
        # explicitly audited assets, before deriving bounds or fitting a scan.
        visual_frame=np.eye(4)
        visual_frame[:3,:3]=Rotation.from_euler('xyz',info.get('visual_rpy_deg',[0,0,0]),degrees=True).as_matrix()
        scene.apply_transform(visual_frame)
        groups=defaultdict(list)
        for node in scene.graph.nodes_geometry:
            matrix,name=scene.graph[node];part=scene.geometry[name].copy()
            part.apply_transform(matrix)
            material=getattr(part.visual,'material',None)
            rgba=getattr(material,'baseColorFactor',None)
            if rgba is None:rgba=getattr(material,'diffuse',None)
            if rgba is None:rgba=getattr(part.visual,'main_color',[170,180,190,255])
            rgba=np.asarray(rgba,dtype=float).ravel()
            if rgba.max()>1:rgba=rgba/255.
            if len(rgba)==3:rgba=np.r_[rgba,1.]
            # Sixteen levels per channel keep the important colour/opacity
            # differences without creating hundreds of render calls.
            color=tuple(np.clip(np.round(rgba*15)/15,0,1))
            groups[color].append(part)
        visuals=[];triangles=0
        for i,(rgba,parts) in enumerate(sorted(groups.items())):
            mesh=trimesh.util.concatenate(parts)
            if len(mesh.vertices)<4 or np.linalg.matrix_rank(mesh.vertices-mesh.vertices.mean(axis=0),tol=1e-7)<3:
                # Some source decals consist of a single triangle. MuJoCo's
                # mesh compiler needs a volume; 0.1 mm is below scan resolution.
                _,_,basis=np.linalg.svd(mesh.vertices-mesh.vertices.mean(axis=0),full_matrices=False)
                shifted=mesh.copy();shifted.vertices+=basis[-1]*.0001
                mesh=trimesh.util.concatenate([mesh,shifted]).convex_hull
            triangles+=len(mesh.faces)
            file=Path(key)/f'colour_{i}.stl';(destination/key).mkdir(exist_ok=True)
            mesh.export(destination/file,file_type='stl')
            visuals.append(dict(file=str(file),rgba=list(rgba),sha256=digest(destination/file)))
        if triangles>50000 or len(visuals)>32:
            raise ValueError('仪器超过轻量模型预算：'+key)
        tree=ET.parse(source/key/'model.urdf').getroot()
        children={j.find('child').get('link') for j in tree.findall('joint')}
        frames={n.get('name'):np.eye(4) for n in tree.findall('link') if n.get('name') not in children}
        pending=list(tree.findall('joint'))
        while pending:
            ready=[j for j in pending if j.find('parent').get('link') in frames]
            if not ready:raise ValueError('仪器URDF不连通：'+key)
            for joint in ready:
                frames[joint.find('child').get('link')]=frames[joint.find('parent').get('link')]@transform(joint.find('origin'))
                pending.remove(joint)
        collisions=[]
        for link in tree.findall('link'):
            for coll in link.findall('collision'):
                matrix=frames[link.get('name')]@transform(coll.find('origin'))
                with warnings.catch_warnings():
                    warnings.simplefilter('ignore',UserWarning)
                    rpy=Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')
                shape=list(coll.find('geometry'))[0]
                if shape.tag not in ('box','cylinder','sphere'):raise ValueError('仅接受上游基础碰撞体：'+shape.tag)
                collisions.append(dict(pose=[*matrix[:3,3],*rpy],shape=shape.tag,dimensions=dict(shape.attrib)))
        assets[key]=dict(label=info['label'],bounds=scene.bounds.tolist(),triangles=triangles,visuals=visuals,collisions=collisions)
    for key,info in spec.get('supplemental_assets',{}).items():
        # Menagerie's published link meshes and kinematic chain, frozen at a
        # documented display pose; not an additional controller or SDK.
        tree=ET.parse(source/key/'model.xml').getroot();mesh_files={Path(m.get('file')).stem:m.get('file') for m in tree.findall('asset/mesh')}
        materials={m.get('name'):list(map(float,m.get('rgba').split())) for m in tree.findall('asset/material')}
        groups=defaultdict(list);collisions=[];home=iter(info['home'])
        def walk(body,parent):
            frame=np.eye(4);frame[:3,3]=np.fromstring(body.get('pos','0 0 0'),sep=' ')
            w,x,y,z=map(float,body.get('quat','1 0 0 0').split());frame[:3,:3]=Rotation.from_quat([x,y,z,w]).as_matrix()
            frame=parent@frame
            joint=body.find('joint')
            if joint is not None:
                axis=np.fromstring(joint.get('axis','0 1 0'),sep=' ');frame[:3,:3]=frame[:3,:3]@Rotation.from_rotvec(axis*next(home)).as_matrix()
            for geom in body.findall('geom'):
                local=np.eye(4);local[:3,3]=np.fromstring(geom.get('pos','0 0 0'),sep=' ')
                w,x,y,z=map(float,geom.get('quat','1 0 0 0').split());local[:3,:3]=Rotation.from_quat([x,y,z,w]).as_matrix();matrix=frame@local
                if geom.get('class')=='visual':
                    mesh=trimesh.load(source/key/'assets'/mesh_files[geom.get('mesh')],force='mesh',process=False)
                    mesh.apply_transform(matrix);groups[tuple(materials[geom.get('material')])].append(mesh)
                else:
                    radius,half=map(float,geom.get('size').split());quat=Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')
                    collisions.append(dict(shape='cylinder',pose=[*matrix[:3,3],*quat],dimensions=dict(radius=radius,length=2*half)))
                    if geom.get('class')!='eef_collision':
                        for side in (-1,1):
                            pos=matrix[:3,3]+matrix[:3,2]*half*side
                            collisions.append(dict(shape='sphere',pose=[*pos,0,0,0],dimensions=dict(radius=radius)))
            for child in body.findall('body'):walk(child,frame)
        walk(tree.find('worldbody/body'),np.eye(4))
        visuals=[];all_bounds=[];triangles=0
        (destination/key).mkdir(exist_ok=True)
        for i,(rgba,parts) in enumerate(sorted(groups.items())):
            mesh=trimesh.util.concatenate(parts);all_bounds.append(mesh.bounds)
            # Preserve Menagerie's authored vertex normals. Recomputing them
            # through STL produces broken-looking open link shells in MuJoCo.
            file=Path(key)/f'colour_{i}.obj';mesh.export(destination/file,include_normals=True);triangles+=len(mesh.faces)
            visuals.append(dict(file=str(file),rgba=list(rgba),sha256=digest(destination/file)))
        if triangles>150000:raise ValueError('机械臂超过固定场景网格预算：'+key)
        bounds=np.array(all_bounds);bounds=np.array([bounds[:,0].min(axis=0),bounds[:,1].max(axis=0)])
        shutil.copy2(source/key/'LICENSE',destination/key/'LICENSE')
        assets[key]=dict(label=info['label'],source=info['source'],license=info['license'],bounds=bounds.tolist(),triangles=triangles,visuals=visuals,collisions=collisions)
    index=dict(format=FORMAT,manifest_sha256=digest(MANIFEST),source=spec['source'],revision=spec['revision'],
               license=spec['license'],credit=spec['credit'],modifications=spec['modifications'],assets=assets)
    (destination/'index.json').write_text(json.dumps(index,ensure_ascii=False,indent=2))


def install():
    spec=manifest();CACHE.mkdir(parents=True,exist_ok=True)
    source=CACHE/'source';source.mkdir(exist_ok=True)
    files=[(source/key/name,entry) for key,item in spec['assets'].items() for name,entry in item['files'].items()]
    files += [(source/name,entry) for name,entry in spec['licenses'].items()]
    files += [(source/key/name,entry) for key,item in spec.get('supplemental_assets',{}).items() for name,entry in item['files'].items()]
    prefix=f"https://huggingface.co/datasets/{spec['dataset']}/resolve/{spec['revision']}/"
    for path,info in files:
        if path.is_file() and digest(path)==info['sha256']:continue
        print('下载实验室模型：'+info['path'],flush=True)
        data=urllib.request.urlopen(info.get('url',prefix+info['path']),timeout=45).read(max(8*1024*1024,info['size'])+1)
        if len(data)!=info['size'] or hashlib.sha256(data).hexdigest()!=info['sha256']:
            raise ValueError('模型校验失败：'+info['path'])
        path.parent.mkdir(parents=True,exist_ok=True);temporary=path.with_suffix(path.suffix+'.part')
        temporary.write_bytes(data);temporary.replace(path)
    environment=CACHE/'converter'
    venv.create(environment,system_site_packages=True,with_pip=False,symlinks=True)
    subprocess.run([str(environment/'bin/python3'),'-m','pip','install','--require-virtualenv',
        '--only-binary=:all:','--disable-pip-version-check',spec['converter'],
        'networkx==3.4.2'],check=True,timeout=120)
    with tempfile.TemporaryDirectory(prefix='convert_',dir=CACHE) as staging:
        subprocess.run([str(environment/'bin/python3'),str(Path(__file__).resolve()),'--convert',staging],check=True,timeout=120)
        for name in spec['licenses']:shutil.copy2(source/name,Path(staging)/name)
        credits=spec['credit']+'\n'+spec['source']+'\n'+spec['license']+'\n'+spec['modifications']+'\n'
        for key,info in spec.get('supplemental_assets',{}).items():
            credits+='\n'+key+'\n'+info['source']+'\n'+info['license']+'; see '+key+'/LICENSE\n'
        (Path(staging)/'ATTRIBUTION.txt').write_text(credits)
        target=CACHE/'converted';old=CACHE/'previous'
        if old.exists():shutil.rmtree(old)
        if target.exists():target.replace(old)
        Path(staging).replace(target)
        Path(staging).mkdir()  # TemporaryDirectory owns the staging name only.
    index=available('chemlab')
    if old.exists():shutil.rmtree(old)  # Drop the prior generated copy only after validation.
    print('实验室模型已就绪：'+str(CACHE/'converted'),flush=True)
    print('仪器许可 '+spec['license']+'；机械臂许可及各自署名见缓存 ATTRIBUTION.txt。',flush=True)
    for key,value in index['assets'].items():print(key,value['triangles'],'三角面，',len(value['visuals']),'组网格',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--convert',type=Path);args=parser.parse_args()
    if args.convert:convert(CACHE/'source',args.convert)
    else:install()
