"""Optional CUDA acceleration for exact measured-joint CAD self-filtering."""

import numpy as np
import torch


def cuda_distance(triangles, points):
    a, b, c = triangles.unbind(1)
    ab, ac = b-a, c-a
    def dot(p, q):
        return (p*q).sum(dim=-1)
    normal = torch.linalg.cross(ab, ac)
    normal_sq = dot(normal, normal)
    projected = points - normal * (dot(points-a, normal)/normal_sq.clamp_min(1e-30))[:, None]
    ap = projected-a
    d00, d01, d11 = dot(ab, ab), dot(ab, ac), dot(ac, ac)
    d20, d21 = dot(ap, ab), dot(ap, ac)
    denominator = (d00*d11-d01*d01).clamp_min(1e-30)
    u, v = (d11*d20-d01*d21)/denominator, (d00*d21-d01*d20)/denominator
    inside = (u>=0) & (v>=0) & (u+v<=1) & (normal_sq>1e-25)
    best = torch.full_like(u, torch.inf)
    for start, end in ((a,b), (b,c), (c,a)):
        edge = end-start
        factor = (dot(points-start,edge)/dot(edge,edge).clamp_min(1e-30)).clamp(0.,1.)
        delta = points-start-factor[:, None]*edge
        best = torch.minimum(best, dot(delta,delta))
    return torch.where(inside, dot(points-projected,points-projected), best).sqrt()


def device(values):
    return torch.as_tensor(values, device='cuda')


class CudaVoxelMeshes:
    def __init__(self, cpu, cell_size=.02):
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA CAD filtering requires an available NVIDIA device')
        self.names = tuple(cpu.visuals)
        self.cell_size = cell_size
        self.tolerance = cpu.tolerance
        self.bbox_tolerance = self.tolerance + 1e-12
        meshes, origins, shapes, link_offsets = [], [], [], []
        cell_keys, triangle_keys = [], []
        cell_offset, triangle_offset = 1, 0
        for name in self.names:
            triangles, _, lo, hi = cpu.visuals[name]
            origin = lo - self.bbox_tolerance
            shape = np.floor((hi + self.bbox_tolerance - origin) / cell_size).astype(np.int64) + 1
            lower = np.floor((triangles.min(1) - self.bbox_tolerance - origin) / cell_size).astype(np.int64)
            upper = np.floor((triangles.max(1) + self.bbox_tolerance - origin) / cell_size).astype(np.int64)
            # Any point within the distance tolerance is in the expanded AABB.
            # Index every voxel intersecting that box before exact distance testing.
            widths = upper - lower + 1
            pair_counts = widths.prod(axis=1)
            local_triangles = np.repeat(np.arange(len(triangles)), pair_counts)
            pair_starts = np.cumsum(pair_counts) - pair_counts
            pair_indexes = np.arange(len(local_triangles)) - pair_starts[local_triangles]
            ny, nz = widths[local_triangles, 1:].T
            x, remainder = np.divmod(pair_indexes, ny * nz)
            y, z = np.divmod(remainder, nz)
            coordinates = lower[local_triangles] + np.column_stack((x, y, z))
            cell_keys.append(np.ravel_multi_index(coordinates.T, shape) + cell_offset)
            triangle_keys.append(local_triangles + triangle_offset)
            meshes.append(triangles)
            origins.append(origin)
            shapes.append(shape)
            link_offsets.append(cell_offset)
            cell_offset += int(shape.prod())
            triangle_offset += len(triangles)
        flat_cells = np.concatenate(cell_keys)
        order = np.argsort(flat_cells, kind='stable')
        cell_counts = np.bincount(flat_cells, minlength=cell_offset)
        self.counts = device(cell_counts)
        self.starts = device(np.cumsum(cell_counts) - cell_counts)
        self.triangle_ids = device(np.concatenate(triangle_keys)[order])
        self.triangles = device(np.concatenate(meshes))
        self.lower = self.triangles.amin(dim=1) - self.bbox_tolerance
        self.upper = self.triangles.amax(dim=1) + self.bbox_tolerance
        self.origins = device(np.stack(origins))
        self.shapes = device(np.stack(shapes))
        self.offsets = device(np.asarray(link_offsets))

    def classify(self, cpu, points, state):
        poses = cpu.poses(state)
        sensor = poses['yaw1'] @ cpu.sensor
        transform = device(np.stack([np.linalg.inv(poses[name]) @ sensor for name in self.names]))
        local = device(np.asarray(points, dtype=np.float64))[None, ...] @ transform[:, :3, :3].transpose(-2, -1)
        local = local + transform[:, None, :3, 3]
        coordinates = ((local - self.origins[:, None, :]) / self.cell_size).floor().long()
        inside = ((coordinates >= 0) & (coordinates < self.shapes[:, None, :])).all(-1)
        sx, sy, sz = coordinates.unbind(-1)
        keys = ((sx * self.shapes[:, 1:2] + sy) * self.shapes[:, 2:3] + sz + self.offsets[:, None])
        keys = torch.where(inside, keys, 0).flatten()
        counts = self.counts[keys]
        pairs = torch.repeat_interleave(counts)
        pair_keys = keys[pairs]
        pair_starts = counts.cumsum(0) - counts
        indexes = self.starts[pair_keys] + torch.arange(len(pairs), device='cuda') - pair_starts[pairs]
        candidates = self.triangle_ids[indexes]
        xyz = local.reshape(-1, 3)[pairs]
        overlap = ((xyz >= self.lower[candidates]) & (xyz <= self.upper[candidates])).all(-1)
        pairs, candidates = pairs[overlap], candidates[overlap]
        distance = cuda_distance(self.triangles[candidates], local.reshape(-1, 3)[pairs])
        matched = distance <= self.tolerance
        hit = torch.zeros(local.shape[:2], dtype=torch.bool, device='cuda')
        hit.view(-1)[pairs[matched]] = True
        mask = hit.any(dim=0).cpu().numpy()
        return mask, dict(zip(self.names, hit.sum(dim=1).cpu().tolist()))
