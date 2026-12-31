#!/usr/bin/env python3
"""Detect low-clearance (tunnel) cells from a 3D PCD map aligned with a 2D map.yaml.

Outputs a ROS OccupancyGrid PGM/YAML pair where detected low-clearance tunnel
cells are marked occupied (pixel 0) and normal cells are free (pixel 254).
Optionally writes a patched copy of map.pgm/map.yaml with tunnel cells opened.
"""
import argparse
from pathlib import Path
import struct
import numpy as np
import yaml


def load_pcd_xyz(pcd_path: Path) -> np.ndarray:
    with pcd_path.open("rb") as f:
        fields = []
        sizes = []
        types = []
        counts = []
        points = 0
        data_fmt = ""
        while True:
            raw_line = f.readline()
            if not raw_line:
                raise ValueError(f"Unexpected EOF in PCD header: {pcd_path}")
            line = raw_line.decode("ascii", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == "FIELDS":
                fields = parts[1:]
            elif key == "SIZE":
                sizes = [int(x) for x in parts[1:]]
            elif key == "TYPE":
                types = parts[1:]
            elif key == "COUNT":
                counts = [int(x) for x in parts[1:]]
            elif key == "POINTS":
                points = int(parts[1])
            elif key == "DATA":
                data_fmt = parts[1].lower()
                break
        if not counts:
            counts = [1] * len(fields)
        if data_fmt == "ascii":
            arr = np.loadtxt(f, dtype=np.float32)
            ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
            xyz = arr[:, [ix, iy, iz]]
        elif data_fmt == "binary":
            type_map = {("F", 4): "f4", ("F", 8): "f8", ("I", 1): "i1", ("I", 2): "i2",
                        ("I", 4): "i4", ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4"}
            dt_fields = []
            for name, sz, tp, cnt in zip(fields, sizes, types, counts):
                code = "<" + type_map[(tp.upper(), sz)]
                dt_fields.append((name, code) if cnt == 1 else (name, code, (cnt,)))
            dt = np.dtype(dt_fields)
            raw = np.frombuffer(f.read(points * dt.itemsize), dtype=dt)
            xyz = np.column_stack((raw["x"], raw["y"], raw["z"])).astype(np.float32)
        else:
            raise ValueError(f"Unsupported PCD DATA format: {data_fmt}")
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def read_pgm(pgm_path: Path) -> np.ndarray:
    with pgm_path.open("rb") as f:
        magic = f.readline().strip()
        if magic != b"P5":
            raise ValueError(f"Only binary P5 PGM is supported, got {magic!r}")
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise ValueError("Truncated PGM header")
            line = line.split(b"#", 1)[0].strip()
            if line:
                tokens.extend(line.split())
        width, height, maxval = int(tokens[0]), int(tokens[1]), int(tokens[2])
        if maxval > 255:
            raise ValueError("16-bit PGM not supported")
        data = np.frombuffer(f.read(width * height), dtype=np.uint8)
        return data.reshape((height, width))


def write_pgm(pgm_path: Path, img: np.ndarray) -> None:
    h, w = img.shape
    with pgm_path.open("wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(img.astype(np.uint8).tobytes())


def dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    if radius_cells <= 0:
        return mask.copy()
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    r2 = radius_cells * radius_cells
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > r2:
                continue
            y0_src = max(0, -dy)
            y1_src = min(h, h - dy)
            x0_src = max(0, -dx)
            x1_src = min(w, w - dx)
            out[y0_src + dy:y1_src + dy, x0_src + dx:x1_src + dx] |= mask[y0_src:y1_src, x0_src:x1_src]
    return out


def denoise_mask(mask: np.ndarray, min_neighbors: int) -> np.ndarray:
    if min_neighbors <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask.astype(np.int32), 1, mode="constant")
    nbrs = np.zeros((h, w), dtype=np.int32)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nbrs += padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
    return mask & (nbrs >= min_neighbors)


def connected_components(mask: np.ndarray):
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    ys, xs = np.nonzero(mask)
    clusters = []
    for sy, sx in zip(ys, xs):
        if visited[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        visited[sy, sx] = True
        pts = []
        while stack:
            cy, cx = stack.pop()
            pts.append((cy, cx))
            for ny in (cy - 1, cy, cy + 1):
                for nx in (cx - 1, cx, cx + 1):
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        clusters.append(pts)
    clusters.sort(key=len, reverse=True)
    return clusters


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map-yaml", type=Path, required=True, help="Path to 2D map.yaml")
    p.add_argument("--pcd", type=Path, required=True, help="Path to aligned 3D scans.pcd")
    p.add_argument("--out-prefix", type=Path, default=None,
                   help="Output prefix (default: <map_dir>/low_clearance)")
    p.add_argument("--body-z-min", type=float, default=0.06,
                   help="Bottom of clear robot body band above local ground (m)")
    p.add_argument("--h-down", type=float, default=0.18,
                   help="Upper bound of hollow body band below tunnel roof (m)")
    p.add_argument("--h-up", type=float, default=0.35,
                   help="Upper bound of low-clearance tunnel roof band above ground (m)")
    p.add_argument("--max-body-pts", type=int, default=3,
                   help="Max points allowed inside [body_z_min, h_down] to still count as hollow")
    p.add_argument("--min-roof-pts", type=int, default=2,
                   help="Min overhead points inside (h_down, h_up] to mark low-clearance")
    p.add_argument("--ground-z-min", type=float, default=-0.35,
                   help="Lowest plausible ground Z in map frame (m)")
    p.add_argument("--ground-z-max", type=float, default=-0.05,
                   help="Highest plausible ground Z in map frame (m), must stay below tunnel roof")
    p.add_argument("--min-neighbors", type=int, default=2,
                   help="3x3 neighbor threshold to remove isolated noise cells")
    p.add_argument("--min-cluster-cells", type=int, default=12,
                   help="Drop connected components smaller than this many cells")
    p.add_argument("--inflate-m", type=float, default=0.20,
                   help="Inflate detected low-clearance mask by this radius (m)")
    p.add_argument("--patch-map", action="store_true",
                   help="Also write <map_dir>/map_tunnel_open.{pgm,yaml} with tunnel cells cleared")
    args = p.parse_args()

    meta = yaml.safe_load(args.map_yaml.read_text(encoding="utf-8"))
    map_dir = args.map_yaml.resolve().parent
    pgm_path = Path(meta["image"])
    if not pgm_path.is_absolute():
        pgm_path = map_dir / pgm_path
    base_img = read_pgm(pgm_path)
    height, width = base_img.shape
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])

    xyz = load_pcd_xyz(args.pcd)
    ix = np.floor((xyz[:, 0] - ox) / res).astype(np.int32)
    iy = np.floor((xyz[:, 1] - oy) / res).astype(np.int32)
    in_bounds = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    ix, iy, z = ix[in_bounds], iy[in_bounds], xyz[in_bounds, 2]

    # Estimate local ground per cell using low points within [ground_z_min, ground_z_max]
    g_mask = (z >= args.ground_z_min) & (z <= args.ground_z_max)
    g_lin = iy[g_mask] * width + ix[g_mask]
    g_z = z[g_mask]
    ground_z = np.full(width * height, np.nan, dtype=np.float32)
    if g_lin.size > 0:
        order = np.argsort(g_lin, kind="mergesort")
        g_lin_s = g_lin[order]
        g_z_s = g_z[order]
        uniq, start_idx, counts = np.unique(g_lin_s, return_index=True, return_counts=True)
        for u, st, cnt in zip(uniq, start_idx, counts):
            seg = g_z_s[st:st + cnt]
            ground_z[u] = float(np.percentile(seg, 15))

    # Fill missing ground cells with median ground height so tunnels with sparse floor still work
    valid_g = ground_z[np.isfinite(ground_z)]
    if valid_g.size == 0:
        raise RuntimeError("No ground points found within [--ground-z-min, --ground-z-max]")
    median_ground = float(np.median(valid_g))
    ground_z_filled = np.where(np.isfinite(ground_z), ground_z, median_ground)

    lin = iy * width + ix
    rel_z = z - ground_z_filled[lin]

    body_hit = (rel_z >= args.body_z_min) & (rel_z <= args.h_down)
    roof_hit = (rel_z > args.h_down) & (rel_z <= args.h_up)

    body_cnt = np.bincount(lin[body_hit], minlength=width * height).reshape((height, width))
    roof_cnt = np.bincount(lin[roof_hit], minlength=width * height).reshape((height, width))

    # Compute mean roof clearance per cell for reporting
    roof_z_sum = np.bincount(lin[roof_hit], weights=rel_z[roof_hit], minlength=width * height).reshape((height, width))

    raw_mask = (body_cnt <= args.max_body_pts) & (roof_cnt >= args.min_roof_pts)
    clean_mask = denoise_mask(raw_mask, args.min_neighbors)

    # Filter out tiny isolated clusters
    clusters = [c for c in connected_components(clean_mask) if len(c) >= args.min_cluster_cells]
    filtered_mask = np.zeros((height, width), dtype=bool)
    for cl in clusters:
        for cy, cx in cl:
            filtered_mask[cy, cx] = True

    inflate_cells = int(round(args.inflate_m / res))
    final_mask = dilate_mask(filtered_mask, inflate_cells)

    # ROS map_server stores row 0 at top (max Y), whereas iy=0 is origin Y (bottom)
    pgm_mask = np.where(np.flipud(final_mask), 0, 254).astype(np.uint8)
    out_prefix = args.out_prefix if args.out_prefix is not None else (map_dir / "low_clearance")
    out_pgm = out_prefix.with_suffix(".pgm")
    out_yaml = out_prefix.with_suffix(".yaml")
    write_pgm(out_pgm, pgm_mask)
    out_meta = dict(meta)
    out_meta["image"] = out_pgm.name
    out_yaml.write_text(yaml.safe_dump(out_meta, sort_keys=False), encoding="utf-8")

    print(f"Map: {width}x{height} @ {res:.3f} m/cell, median_ground_z={median_ground:.3f} m")
    print(f"Bands: body=[+{args.body_z_min:.2f}, +{args.h_down:.2f}] m, roof=(+{args.h_down:.2f}, +{args.h_up:.2f}] m")
    print(f"Raw cells={int(raw_mask.sum())}, denoised={int(clean_mask.sum())}, "
          f"kept_clusters={len(clusters)}, inflated_cells={int(final_mask.sum())}")
    for idx, cl in enumerate(clusters[:10]):
        ys = np.array([c[0] for c in cl])
        xs = np.array([c[1] for c in cl])
        x_min, x_max = ox + xs.min() * res, ox + (xs.max() + 1) * res
        y_min, y_max = oy + ys.min() * res, oy + (ys.max() + 1) * res
        mean_clr = float(roof_z_sum[ys, xs].sum() / max(1, roof_cnt[ys, xs].sum()))
        area = len(cl) * res * res
        print(f"  Cluster {idx}: cells={len(cl)} ({area:.2f} m^2) "
              f"x=[{x_min:.2f}, {x_max:.2f}] y=[{y_min:.2f}, {y_max:.2f}] mean_clearance={mean_clr:.2f} m")
    print(f"Saved: {out_yaml} and {out_pgm}")

    if args.patch_map:
        patched = base_img.copy()
        patched[np.flipud(filtered_mask)] = 254
        p_pgm = map_dir / "map_tunnel_open.pgm"
        p_yaml = map_dir / "map_tunnel_open.yaml"
        write_pgm(p_pgm, patched)
        p_meta = dict(meta)
        p_meta["image"] = p_pgm.name
        p_yaml.write_text(yaml.safe_dump(p_meta, sort_keys=False), encoding="utf-8")
        print(f"Saved patched map: {p_yaml} and {p_pgm}")


if __name__ == "__main__":
    main()
