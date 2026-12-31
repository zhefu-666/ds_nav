"""Read the same metric field mesh, transforms and colliders as the Fortress world."""
from functools import lru_cache
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

RESOURCES = Path(__file__).resolve().parents[1]/'src/simulation_integration/huananhu_sim_resources'
WORLD = RESOURCES/'worlds/rmul_2027_world.sdf'
FIELD = RESOURCES/'models/rmul_2027/model.sdf'
WORLD_XML = ET.parse(WORLD)
MODEL = ET.parse(FIELD)
POSE = tuple(map(float,WORLD_XML.findtext("world/model[@name='rmul_2027']/pose").split()))
URI = MODEL.findtext('.//visual/geometry/mesh/uri')
MESH = RESOURCES/'models'/URI.removeprefix('model://')
if POSE[3:] != (math.pi,0.,0.) or WORLD_XML.findtext("world/model[@name='rmul_2027']/include/uri") != 'model://rmul_2027':
    raise ValueError('unexpected RMUL field rotation or include')


def blockers():
    for box in MODEL.findall('.//collision'):
        x,y,z,roll,pitch,yaw = map(float,box.findtext('pose').split())
        if roll or pitch or yaw:
            raise ValueError('expected axis-aligned field boxes')
        center = POSE[0]+x, POSE[1]-y, POSE[2]-z
        size = map(float,box.findtext('geometry/box/size').split())
        yield tuple((c-w/2,c+w/2) for c,w in zip(center,size))


BOXES = tuple(blockers())
# Highland decks are traversable surfaces in the kinematic backend. Keep the
# supports, end beams, tunnel roof, workbenches and perimeter as solid boxes.
OBSTACLES = tuple((bounds, node.get('name').endswith('_tunnel_metal_roof'))
                  for node, bounds in zip(MODEL.findall('.//collision'), BOXES)
                  if node.get('name') not in ('west_roof', 'east_roof'))


@lru_cache(maxsize=1)
def surfaces():
    data = MESH.read_bytes()
    count = int.from_bytes(data[80:84],'little')
    if count < 1 or len(data)!=84+50*count:
        raise ValueError('expected binary RMUL STL')
    dtype = [('normal','<f4',3),('vertices','<f4',(3,3)),('attr','<u2')]
    triangles = np.frombuffer(data,dtype=dtype,offset=84)['vertices']*[1.,-1.,-1.]+POSE[:3]
    if not np.isfinite(triangles).all():
        raise ValueError('non-finite field coordinates')
    return triangles


def layers(x, y):
    """All vertical intersections, keeping the tunnel floor and ceiling separate."""
    p,q,r = surfaces().transpose(1,0,2)
    a,b = q-p,r-p
    det = a[:,0]*b[:,1]-a[:,1]*b[:,0]
    det[abs(det)<1.e-12] = np.nan
    dx,dy = x-p[:,0],y-p[:,1]
    v = (dx*b[:,1]-dy*b[:,0])/det
    w = (dy*a[:,0]-dx*a[:,1])/det
    z = p[:,2]+v*a[:,2]+w*b[:,2]
    return np.unique(z[(v>=-1.e-6)&(w>=-1.e-6)&(v+w<=1.000001)].round(5)).tolist()


@lru_cache(maxsize=2)
def tunnel_layers(sign):
    levels = layers(-2.5*sign,1+3.46*sign)
    if len(levels) != 4:
        raise ValueError('expected tunnel base, floor, underside and top in RMUL STL')
    return tuple(levels)


def tunnel_clearance_m(point, height):
    """Signed headroom at the robot centre, without passable's footprint margin."""
    x, y = point[:2]
    for ((left,right),(bottom,top),(low,_)), is_roof in OBSTACLES:
        if is_roof and left <= x <= right and bottom <= y <= top:
            _, floor, ceiling, _ = tunnel_layers(1 if x < 0 else -1)
            return min(low, ceiling) - (height + floor)
    return None


def passable(point, height):
    """Conservative 2-D footprint around the compact 320 x 260 mm chassis."""
    x, y = point
    if abs(x)>6 or abs(y-1)>4:
        return False
    for ((left,right),(bottom,top),(low,_)), overhead in OBSTACLES:
        if left-.21 < x < right+.21 and bottom-.21 < y < top+.21:
            if not overhead:
                return False
            _, floor, ceiling, _ = tunnel_layers(1 if x<0 else -1)
            if height+floor >= min(low, ceiling)-1e-9:
                return False
    return True


def overview():
    """Top-view triangles within the playing field, bottom to top."""
    t = surfaces()
    p,q,r = t.transpose(1,0,2)
    normal = np.cross(q-p,r-p)
    selected = (abs(normal[:,2])>1.e-7) & (t[:,:,2].min(axis=1)>.0801)
    faces = t[selected]
    z = faces[:,:,2].mean(axis=1)
    ids = np.argsort(z)
    return np.column_stack((z[ids],faces[ids,:,:2].reshape(-1,6))).round(5).tolist()


def field_report():
    mesh = surfaces()
    info = dict(uri=URI, sha256=hashlib.sha256(MESH.read_bytes()).hexdigest(),
                triangles=len(mesh), world_pose=POSE, collisions=len(list(blockers())),
                bounds_m=[mesh.min(axis=(0,1)).round(5).tolist(),mesh.max(axis=(0,1)).round(5).tolist()],
                floor_m=layers(-4,1)[-1], center_m=layers(0,1)[-1], sides={})
    for team, sign in [('red',1),('blue',-1)]:
        tunnel = tunnel_layers(sign)
        info['sides'][team] = dict(tunnel_layers_m=tunnel,
            clearance_m=round(tunnel[-2]-tunnel[-3],5),
            raised_floor_m=layers(-2.5*sign,1+1.9*sign)[-1],
            high_zone_m=layers(-2.5*sign,1+.8*sign)[-1],
            bench_m=layers(-5.625*sign,1+3.775*sign)[-1])
    return info
