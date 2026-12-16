"""Offline reference volume on the native grid. Never loaded by the flight stack."""
import numpy as np
from scipy import ndimage
from tools.hm3d.box_audit import intersects


def surface_cells(triangles, origin, shape, resolution):
    """Rasterize triangle surfaces with exact triangle/cell intersection."""
    grid = np.zeros(shape, bool)
    for batch in range(0, len(triangles), 4096):
        mesh = (triangles[batch:batch+4096] - origin) / resolution
        lower = np.maximum(np.ceil(mesh.min(axis=1)).astype(int) - 1, 0)
        upper = np.minimum(np.floor(mesh.max(axis=1)).astype(int) + 1, shape)
        sizes = (upper - lower).clip(min=0)
        counts = sizes.prod(axis=1)
        face = np.repeat(np.arange(len(mesh)), counts)
        offset = np.arange(len(face)) - (counts.cumsum() - counts)[face]
        x, rest = np.divmod(offset, sizes[face, 1] * sizes[face, 2])
        y, z = np.divmod(rest, sizes[face, 2])
        cells = lower[face] + np.column_stack((x, y, z))
        for start in range(0, len(face), 16384):
            sl = slice(start, start + 16384)
            hit = intersects(mesh[face[sl]], cells[sl, None, :] + .5, np.full(3, .5))
            grid[tuple(cells[sl][hit].T)] = True
    return grid


def reachable(runtime, occupied, resolution=.3, clearance=.6):
    """Six-connected, clearance-inflated, within flight limits, seeded at launch."""
    lo, hi = np.array(runtime['bounds'], float)
    start = np.array(runtime['fleet_starts'][0])
    origin = tuple(np.floor((start - lo) / resolution).astype(int))
    radius = int(np.ceil(clearance / resolution))
    free = ~ndimage.maximum_filter(occupied, size=2 * radius + 1)
    for axis, size in enumerate(free.shape):
        centers = lo[axis] + (np.arange(size) + .5) * resolution
        low, high = (runtime['racer_flight_limits'] if axis == 2
                     else (lo[axis] + clearance, hi[axis] - clearance))
        np.moveaxis(free, axis, 0)[(centers < low) | (centers > high)] = False
    labels, _ = ndimage.label(free)
    if not labels[origin]:
        raise ValueError('Launch cell blocked on reference grid')
    return labels == labels[origin]


def scene_meshes(scene, geometry='collision'):
    """Resolve static geometry in prepared room, Depot and HM3D bundles."""
    import xml.etree.ElementTree as ET
    from pathlib import Path
    from urllib.parse import unquote
    import trimesh
    from scipy.spatial.transform import Rotation
    world = ET.parse(scene/'scene.sdf').find('world')

    def transform(element):
        pose = list(map(float, element.findtext('pose', '0 0 0 0 0 0').split()))
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_euler('xyz', pose[3:]).as_matrix()
        matrix[:3, 3] = pose[:3]
        return matrix

    def resolve(uri):
        if uri.startswith('file://'):
            return Path(unquote(uri[7:]))
        name = uri.removeprefix('model://')
        if name.startswith('person_standing/'):
            return Path(__file__).resolve().parents[2]/'external/rgbd_scene_assets'/name
        return scene/'models'/name

    for element in list(world.findall('model')) + list(world.findall('include')):
        if element.tag == 'include':
            name = element.findtext('name') or element.findtext('uri').split('/')[-1]
            if name == 'annual_x500_0':
                continue
            model = ET.parse(resolve(element.findtext('uri')+'/model.sdf')).find('model')
        else:
            name = element.get('name')
            model = element
        for link in model.findall('link'):
            for part in link.findall(geometry):
                shape = part.find('geometry')[0]
                if shape.tag == 'mesh':
                    mesh = trimesh.load_scene(resolve(shape.findtext('uri')), process=False,
                                              skip_materials=True).to_mesh()
                elif shape.tag == 'box':
                    mesh = trimesh.creation.box(np.fromstring(shape.findtext('size'), sep=' '))
                elif shape.tag == 'capsule':
                    mesh = trimesh.creation.capsule(height=float(shape.findtext('length')),
                                                    radius=float(shape.findtext('radius')))
                elif shape.tag == 'sphere':
                    mesh = trimesh.creation.icosphere(radius=float(shape.findtext('radius')))
                else:
                    raise ValueError(shape.tag)
                mesh.apply_transform(transform(element) @ transform(link) @ transform(part))
                yield name, mesh


def audit(scene, output):
    import json
    import hashlib
    runtime = json.loads((scene/'runtime.json').read_text())
    people = json.loads((scene/'evaluation-truth.json').read_text())['people']
    ids = {p['id'] for p in people}
    lo, hi = np.asarray(runtime['bounds'])
    shape = np.ceil((hi - lo)/.3).astype(int)
    occupied = np.zeros(shape, bool)
    names = set()
    for name, mesh in scene_meshes(scene):
        names.add(name)
        occupied |= surface_cells(mesh.triangles, lo, shape, .3)
    if not ids <= names or len(ids) != len(people):
        raise ValueError('Missing or duplicate actor')
    mask = reachable(runtime, occupied)
    output.mkdir(parents=True, exist_ok=False)
    np.save(output/'flyable.npy', mask)
    report = dict(origin=lo.tolist(), shape=shape.tolist(), resolution=.3, clearance=.6,
                  bounds=runtime['bounds'], start=runtime['fleet_starts'][0],
                  flight_limits=runtime['racer_flight_limits'], ids=sorted(ids),
                  flyable_cells=int(mask.sum()), volume_m3=round(float(mask.sum())*.3**3, 6),
                  mask_sha256=hashlib.sha256((output/'flyable.npy').read_bytes()).hexdigest())
    (output/'volume.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


if __name__ == '__main__':
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(audit(args.scene, args.output))
