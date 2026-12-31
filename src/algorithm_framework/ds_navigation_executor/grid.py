"""Immutable static prior-map snapshot and independent 8-connected A*."""
import hashlib
import heapq
from itertools import product
import math
from pathlib import Path
from copy import copy
import time
from xml.etree import ElementTree

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import yaml


def field_obstacles(world_path, model_path, names):
    """Project named physical collision boxes from the active world to the map plane."""
    world = ElementTree.parse(world_path)
    inner = ElementTree.parse(model_path).getroot().find('model')
    outer = world.find(f"world/model[@name='{inner.attrib['name']}']")
    include = outer.find('include')
    if include.findtext('uri').strip() != 'model://' + model_path.parent.name:
        raise ValueError('field model URI does not match the simulation world')

    def transform(vertices, element):
        pose = element.find('pose')
        if pose is None:
            return vertices
        if pose.get('relative_to') or pose.get('rotation_format', 'euler_rpy') != 'euler_rpy':
            raise ValueError('unsupported field collision pose')
        x, y, z, roll, pitch, yaw = [float(value) for value in pose.text.split()]
        return Rotation.from_euler('xyz', [roll, pitch, yaw]).apply(vertices) + [x, y, z]

    boxes = []
    for name in names:
        for link in inner.findall('link'):
            collision = link.find(f"collision[@name='{name}']")
            if collision is not None:
                break
        else:
            raise ValueError(f'field collision not found: {name}')
        dimensions = [float(value) for value in collision.findtext('geometry/box/size').split()]
        vertices = np.array(list(product(*[(-size/2, size/2) for size in dimensions])))
        for part in (collision, link, inner, include, outer):
            vertices = transform(vertices, part)
        boxes.append((vertices[:, :2].min(axis=0), vertices[:, :2].max(axis=0)))
    return boxes


class Grid:
    def __init__(self, path, factor, clearance, scene=None):
        path = Path(path)
        metadata = path.read_bytes()
        spec = yaml.safe_load(metadata)
        image_path = path.parent / spec['image']
        with Image.open(image_path) as image:
            gray = np.asarray(image.convert('L'), dtype=np.float64)[::-1] / 255.
        self.origin = tuple(spec['origin'][:2])
        if spec['origin'][2] != 0 or factor < 1 or not 0 < spec['free_thresh'] < spec['occupied_thresh'] < 1:
            raise ValueError('unsupported map origin or occupancy configuration')
        self.cell = float(spec['resolution']) * factor
        if not math.isfinite(self.cell) or self.cell <= 0 or not math.isfinite(clearance) or clearance <= 0:
            raise ValueError('invalid grid scale or clearance')
        # Conservative reduction. A block with any unknown or occupied pixel is occupied.
        probability = gray if spec['negate'] else 1. - gray
        free = probability < spec['free_thresh']
        scene_hash = b''
        if scene:
            world, model, names = scene
            resolution = float(spec['resolution'])
            x = self.origin[0] + resolution * (np.arange(free.shape[1]) + .5)
            y = self.origin[1] + resolution * (np.arange(free.shape[0]) + .5)
            for lower, upper in field_obstacles(world, model, names):
                occupied_x = (lower[0] - .5*resolution <= x) & (x <= upper[0] + .5*resolution)
                occupied_y = (lower[1] - .5*resolution <= y) & (y <= upper[1] + .5*resolution)
                free[np.ix_(occupied_y, occupied_x)] = False
            scene_hash = world.read_bytes() + model.read_bytes() + repr(names).encode()
        height, width = (length // factor for length in free.shape)
        free = free[:height*factor, :width*factor].reshape(height, factor, width, factor)
        free = free.all(axis=(1, 3))
        self.prior_free = free
        self.prior_free.setflags(write=False)
        distance = distance_transform_edt(np.pad(free, 1, constant_values=False))[1:-1, 1:-1]
        self.safe = distance * self.cell >= clearance + math.sqrt(2) * self.cell
        self.safe.setflags(write=False)
        self.motion_guard = None
        self.width, self.height = width, height
        self.version = hashlib.sha256(metadata + image_path.read_bytes() +
                                      repr((factor, clearance)).encode() + scene_hash).hexdigest()

    def with_mask(self, mask):
        snapshot = copy(self)
        snapshot.safe = mask
        snapshot.safe.setflags(write=False)
        return snapshot

    def planning_reserve(self):
        # An extra band between the reference and the actuator guard covers
        # tracking error and the short forward command check near corners.
        distance = distance_transform_edt(np.pad(self.safe, 1))[1:-1, 1:-1]
        reserve = self.with_mask(self.safe & (distance * self.cell >= .075))
        reserve.motion_guard = self
        return reserve

    def index(self, point):
        return tuple(math.floor((value - origin) / self.cell)
                     for value, origin in zip(point, self.origin))

    def center(self, index):
        return tuple(origin + (cell + .5) * self.cell for cell, origin in zip(index, self.origin))

    def contains(self, point):
        x, y = self.index(point)
        return self.traversable(x, y)

    def traversable(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height and bool(self.safe[y, x])

    def line_clear(self, start, end):
        count = max(1, math.ceil(math.dist(start, end) / (.25 * self.cell)))
        previous = self.index(start)
        for step in range(count + 1):
            fraction = step / count
            x, y = self.index(tuple(a + fraction * (b - a) for a, b in zip(start, end)))
            old_x, old_y = previous
            if (not self.traversable(x, y) or not self.traversable(old_x, y)
                    or not self.traversable(x, old_y)):
                return False
            previous = x, y
        return True


class AStar:
    def __init__(self, _profile=None, _library=None):
        pass

    def plan(self, request, grid):
        start, end = request.state[:2], request.goal[:2]
        if not grid.contains(start) or not grid.contains(end):
            return None
        if grid.line_clear(start, end):
            return [start, end]
        source, goal = grid.index(start), grid.index(end)
        queue = [(math.dist(source, goal), 0., source)]
        cost, parent = {source: 0.}, {}
        while queue:
            if time.monotonic() >= request.deadline:
                raise TimeoutError
            _, distance, cell = heapq.heappop(queue)
            if distance != cost[cell]:
                continue
            if cell == goal:
                return self.simplify(grid, start, end, source, goal, parent, request.deadline)
            x, y = cell
            for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1),
                           (1, 1), (-1, 1), (-1, -1), (1, -1)):
                neighbor = x + dx, y + dy
                candidate = distance + math.hypot(dx, dy)
                if (candidate >= cost.get(neighbor, math.inf) or
                        not grid.traversable(*neighbor) or not grid.traversable(x + dx, y) or
                        not grid.traversable(x, y + dy)):
                    continue
                cost[neighbor], parent[neighbor] = candidate, cell
                heapq.heappush(queue, (candidate + math.dist(neighbor, goal), candidate, neighbor))
        return None

    @staticmethod
    def simplify(grid, start, end, source, goal, parent, deadline):
        cells = [goal]
        while cells[-1] != source:
            cells.append(parent[cells[-1]])
        route = [start, *(grid.center(cell) for cell in cells[-2:0:-1]), end]
        simplified, index = [start], 0
        while index < len(route) - 1:
            if time.monotonic() >= deadline:
                raise TimeoutError
            next_index = index + 1
            while next_index + 1 < len(route) and grid.line_clear(route[index], route[next_index + 1]):
                if time.monotonic() >= deadline:
                    raise TimeoutError
                next_index += 1
            if not grid.line_clear(route[index], route[next_index]):
                return None
            simplified.append(route[next_index])
            index = next_index
        return simplified
