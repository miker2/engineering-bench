"""Fuse a gimbal depth scan into one coloured point cloud.

Each depth pixel is back-projected with the depth camera's intrinsics and
placed by the gimbal kinematics: world = O(psi, theta) @ (X + c), where O is
the camera orientation from the calibrated axes and c the camera's offset
from the rotation centre. The depth focal length (not readable without
librealsense) and c are fitted by making overlapping neighbouring poses
agree. Points are then coloured from the colour camera, put in a level
frame (Z up along the pan axis, X along yaw 0, Y left) and voxel-averaged.

Structure-from-motion (e.g. COLMAP) isn't used: the gimbal only rotates
the camera, so the views have almost no baseline to triangulate from.
"""

import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from .calibration import GimbalCalibration
from .kinematics import axis_rotation

DEPTH_TO_COLOUR_M = np.array([0.015, 0.0, 0.0])   # D435i colour imager ~15 mm from the depth origin


class Scan:
    def __init__(self, directory, min_m=0.3, max_m=4.0):
        d = Path(directory)
        meta = json.loads((d / "scan.json").read_text())
        self.cal = GimbalCalibration.from_dict(meta["calibration"])
        kin = self.cal.kinematics
        self.kin = kin
        self.W, self.H = meta["depth_size"]
        self.CW, self.CH = meta["colour_size"]
        self.poses = meta["poses"]
        self.depths = [np.load(d / f"{p['name']}_depth.npy").astype(np.float32) / 1000 for p in self.poses]
        self.colours = [np.asarray(Image.open(d / f"{p['name']}_colour.png").convert("RGB")) for p in self.poses]
        self.O = [axis_rotation(kin.pan, p["psi"]) @ axis_rotation(kin.tilt, p["theta"]) for p in self.poses]
        self.min_m, self.max_m = min_m, max_m
        self.colour_focal = self.cal.notes["focal_px"] * self.CW / self.cal.notes["image_width"]

    def points(self, k, focal, stride=1):
        """Camera-frame points (x right, y down, z forward) of pose k's depth."""
        d = self.depths[k][::stride, ::stride]
        v, u = np.mgrid[0:self.H:stride, 0:self.W:stride]
        m = (d > self.min_m) & (d < self.max_m)
        z = d[m]
        return np.stack([(u[m] - self.W / 2) / focal * z, (v[m] - self.H / 2) / focal * z, z], 1)

    def world(self, k, X, offset):
        return (self.O[k] @ (X + offset).T).T

    def neighbours(self):
        """Pairs of poses next to each other in the grid."""
        key = {(round(p["psi"], 1), round(p["theta"], 1)): i for i, p in enumerate(self.poses)}
        pans = sorted({a for a, _ in key}); tilts = sorted({b for _, b in key})
        pairs = []
        for a, t in enumerate(tilts):
            for b, p in enumerate(pans):
                i = key.get((p, t))
                for j in (key.get((pans[b + 1], t)) if b + 1 < len(pans) else None,
                          key.get((p, tilts[a + 1])) if a + 1 < len(tilts) else None):
                    if i is not None and j is not None:
                        pairs.append((i, j))
        return pairs


def misalignment(scan, focal, offset, pairs, stride=4, cap_m=0.10):
    """Mean over pairs of the median nearest-point distance (m) between overlapping poses."""
    from scipy.spatial import cKDTree
    meds = []
    for i, j in pairs:
        A = scan.world(i, scan.points(i, focal, stride), offset)
        B = scan.world(j, scan.points(j, focal, stride), offset)
        if len(A) < 200 or len(B) < 200:
            continue
        dist, _ = cKDTree(B).query(A, distance_upper_bound=cap_m)
        dist = dist[np.isfinite(dist)]
        if len(dist) > 100:
            meds.append(np.median(dist))
    return float(np.mean(meds)) if meds else float("inf")


def fit_geometry(scan, focal0=424.0):
    """(depth focal px, camera offset m, misalignment before, after) from neighbour agreement."""
    from scipy.optimize import minimize
    pairs = scan.neighbours()[::2]
    f = lambda x: misalignment(scan, x[0], x[1:4], pairs)
    x0 = np.array([focal0, 0.0, 0.0, 0.0])
    simplex = [x0] + [x0 + d for d in ([15, 0, 0, 0], [0, .03, 0, 0], [0, 0, .03, 0], [0, 0, 0, .03])]
    res = minimize(f, x0, method="Nelder-Mead",
                   options={"xatol": 5e-4, "fatol": 1e-5, "maxiter": 400, "initial_simplex": simplex})
    return float(res.x[0]), res.x[1:4], f(x0), float(res.fun)


def fuse(scan, focal, offset, voxel_m=0.01, min_hits=2):
    """(points Nx3 in the level frame, colours Nx3 uint8), voxel-averaged."""
    pts, cols = [], []
    for k in range(len(scan.poses)):
        X = scan.points(k, focal)
        Xc = X + DEPTH_TO_COLOUR_M
        cu = np.round(Xc[:, 0] / Xc[:, 2] * scan.colour_focal + scan.CW / 2).astype(int)
        cv = np.round(Xc[:, 1] / Xc[:, 2] * scan.colour_focal + scan.CH / 2).astype(int)
        inside = (cu >= 0) & (cu < scan.CW) & (cv >= 0) & (cv < scan.CH)
        pts.append(scan.world(k, X[inside], offset))
        cols.append(scan.colours[k][cv[inside], cu[inside]])
    return voxelize(level(np.concatenate(pts), scan.kin), np.concatenate(cols), voxel_m, min_hits)


def level(points, kin):
    """Camera-reference points -> X forward (yaw 0), Y left, Z up along the pan axis."""
    return np.stack([points @ kin.f0, points @ kin.l0, points @ kin.pan], 1)


def voxelize(points, colours, voxel_m, min_hits=1):
    keys = np.floor(points / voxel_m).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    P = np.zeros((len(counts), 3)); C = np.zeros((len(counts), 3))
    np.add.at(P, inv, points); np.add.at(C, inv, colours.astype(float))
    P /= counts[:, None]; C /= counts[:, None]
    keep = counts >= min_hits
    return P[keep], C[keep].round().astype(np.uint8)


def write_ply(path, points, colours):
    rec = np.zeros(len(points), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    rec["x"], rec["y"], rec["z"] = np.asarray(points).T
    rec["r"], rec["g"], rec["b"] = np.asarray(colours).T
    with open(path, "wb") as fh:
        fh.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(rec)}\n"
                  "property float x\nproperty float y\nproperty float z\n"
                  "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        fh.write(rec.tobytes())


def read_ply(path):
    data = Path(path).read_bytes()
    head, body = data.split(b"end_header\n", 1)
    n = int(next(l for l in head.decode().splitlines() if l.startswith("element vertex")).split()[-1])
    rec = np.frombuffer(body, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")], count=n)
    return np.stack([rec["x"], rec["y"], rec["z"]], 1), np.stack([rec["r"], rec["g"], rec["b"]], 1)


def _splat(uv, depth, cols, size, r=1):
    W, H = size
    img = np.full((H, W, 3), 255, np.uint8)
    u = np.round(uv[:, 0]).astype(int); v = np.round(uv[:, 1]).astype(int)
    order = np.argsort(-depth)                   # far first; nearer points overwrite
    for du in range(-r, r + 1):
        for dv in range(-r, r + 1):
            uu, vv = u[order] + du, v[order] + dv
            ok = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
            img[vv[ok], uu[ok]] = cols[order][ok]
    return img


def render_top(points, colours, below_m=0.8, px_per_m=120):
    """Top-down view of everything lower than below_m above the gimbal (hides the ceiling)."""
    m = points[:, 2] < below_m
    Q, C = points[m], colours[m]
    x0, x1 = np.percentile(Q[:, 0], [0.5, 99.5]); y0, y1 = np.percentile(Q[:, 1], [0.5, 99.5])
    W, H = int((y1 - y0) * px_per_m) + 40, int((x1 - x0) * px_per_m) + 40
    uv = np.stack([(y1 - Q[:, 1]) * px_per_m + 20, (x1 - Q[:, 0]) * px_per_m + 20], 1)
    img = Image.fromarray(_splat(uv, -Q[:, 2], C, (W, H)))
    d = ImageDraw.Draw(img)
    gx, gy = y1 * px_per_m + 20, x1 * px_per_m + 20
    d.ellipse([gx - 6, gy - 6, gx + 6, gy + 6], outline=(255, 0, 0), width=3)
    d.line([gx, gy, gx, gy - 40], fill=(255, 0, 0), width=3)
    d.text((10, 5), f"top-down, 1 m = {px_per_m} px; red: gimbal, facing up", fill=(0, 0, 0))
    return img


def render_perspective(points, colours, eye=(-1.5, 0.0, 1.2), look=(1.5, 0.0, -0.4), size=(1280, 800), focal=700):
    eye, look = np.asarray(eye, float), np.asarray(look, float)
    fwd = (look - eye) / np.linalg.norm(look - eye)
    left = np.cross([0, 0, 1], fwd); left /= np.linalg.norm(left)
    up = np.cross(fwd, left)
    V = points - eye
    z = V @ fwd; k = z > 0.2
    uv = np.stack([-(V[k] @ left) / z[k] * focal + size[0] / 2, -(V[k] @ up) / z[k] * focal + size[1] / 2], 1)
    return Image.fromarray(_splat(uv, z[k], colours[k], size))


def build(scan_dir, out_dir, voxel_m=0.01, log=print):
    """Fit, fuse and write map.ply, map.json and previews; returns the summary."""
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    scan = Scan(scan_dir)
    focal, offset, before, after = fit_geometry(scan)
    log(f"depth focal {focal:.1f} px ({scan.W} wide, horizontal FOV {np.degrees(2 * np.arctan(scan.W / 2 / focal)):.1f} deg); "
        f"camera offset from the rotation centre {np.round(offset * 1000, 1)} mm (x right, y down, z forward)")
    log(f"neighbouring poses agree to {after * 1000:.1f} mm (median nearest point; {before * 1000:.1f} mm before fitting)")
    P, C = fuse(scan, focal, offset, voxel_m)
    log(f"{len(P):,} voxels of {voxel_m * 100:.0f} cm")
    write_ply(out / "map.ply", P, C)
    render_top(P, C).save(out / "preview_top.png")
    render_perspective(P, C).save(out / "preview_perspective.png")
    summary = {"depth_focal_px": focal, "camera_offset_m": [float(v) for v in offset], "voxel_m": voxel_m,
               "neighbour_misalignment_mm": [before * 1000, after * 1000], "points": len(P),
               "frame": "X forward (yaw 0), Y left, Z up along the pan axis; origin at the rotation centre"}
    (out / "map.json").write_text(json.dumps(summary, indent=1))
    return summary
