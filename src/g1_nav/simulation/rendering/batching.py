"""Batch opaque static boxes without changing their surfaces or physics."""
import copy
from collections import defaultdict
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from g1_nav.simulation.maps import pose_matrix


_CORNERS = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                     [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]])
_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
          (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
_NORMALS = np.array([[0, 0, -1], [0, 0, 1], [0, -1, 0],
                     [1, 0, 0], [0, 1, 0], [-1, 0, 0]])


def _opaque(visual):
    if float(visual.findtext('transparency', '0')) > 0:
        return False
    for field in ('ambient', 'diffuse'):
        rgba = visual.findtext('material/' + field, '').split()
        if len(rgba) == 4 and float(rgba[3]) < 1:
            return False
    return True


def _write_boxes(path, visuals):
    """Keep twelve triangles and six flat face normals per original box."""
    with path.open('w') as output:
        for index, visual in enumerate(visuals):
            frame = pose_matrix(visual.findtext('pose'))
            size = np.fromstring(visual.findtext('geometry/box/size'), sep=' ')
            vertices = (_CORNERS * size / 2) @ frame[:3, :3].T + frame[:3, 3]
            normals = _NORMALS @ frame[:3, :3].T
            for vertex in vertices:
                output.write('v ' + ' '.join(format(x, '.17g') for x in vertex) + '\n')
            for normal in normals:
                output.write('vn ' + ' '.join(format(x, '.17g') for x in normal) + '\n')
            for face_index, face in enumerate(_FACES):
                for triangle in (face[:3], (face[0], face[2], face[3])):
                    output.write('f ' + ' '.join(
                        f'{index * 8 + corner + 1}//{index * 6 + face_index + 1}'
                        for corner in triangle) + '\n')


def batch_static_boxes(world, folder):
    """Merge equal-material boxes within each link; retain model/link frames.

    Meshes, cylinders, glass, dynamic objects and the cutaway wall stay as
    authored. Only visual elements change; collisions and map inputs do not.
    Generated OBJ files belong to this simulation's cache.
    """
    folder = Path(folder)
    before = len(world.findall('.//visual'))
    boxes = batches = 0
    for model in world.findall('model'):
        if (model.findtext('static') != 'true' or
                model.get('name') == 'corridor_outer_wall'):
            continue
        for link in model.findall('link'):
            groups = defaultdict(list)
            for visual in link.findall('visual'):
                if visual.find('geometry/box') is None or not _opaque(visual):
                    continue
                pose = visual.find('pose')
                if pose is not None and pose.get('relative_to'):
                    continue
                # Preserve every material / visibility / shadow setting.
                settings = tuple(ET.tostring(item) for item in visual
                                 if item.tag not in ('geometry', 'pose'))
                groups[settings].append(visual)
            for visuals in groups.values():
                if len(visuals) < 2:
                    continue
                folder.mkdir(parents=True, exist_ok=True)
                path = folder / f'boxes_{batches}.obj'
                _write_boxes(path, visuals)
                merged = copy.deepcopy(visuals[0])
                merged.set('name', visuals[0].get('name') + '_batch')
                for item in list(merged):
                    if item.tag in ('geometry', 'pose'):
                        merged.remove(item)
                mesh = ET.SubElement(ET.SubElement(merged, 'geometry'), 'mesh')
                ET.SubElement(mesh, 'uri').text = path.resolve().as_uri()
                for visual in visuals:
                    link.remove(visual)
                link.append(merged)
                boxes += len(visuals)
                batches += 1
    return dict(boxes=boxes, batches=batches, visuals_before=before,
                visuals_after=len(world.findall('.//visual')))
