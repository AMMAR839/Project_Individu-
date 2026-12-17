"""Keep a map-bound parked LiDAR pose and check it against a fresh scan."""

import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
from scipy.spatial import cKDTree


def scan_signature(records):
    xyz = np.column_stack([records[key].ravel() for key in ('x', 'y', 'z')])
    radius = np.hypot(xyz[:, 0], xyz[:, 1])
    xyz = xyz[np.isfinite(xyz).all(axis=1) & (radius >= 1.) & (radius <= 12.)
              & (xyz[:, 2] >= -.85) & (xyz[:, 2] <= 2.)]
    if not len(xyz):
        return np.empty((0, 3))
    cells = np.unique(np.floor(xyz / .22).astype(np.int16), axis=0)
    step = max(1, math.ceil(len(cells) / 3500))
    return (cells[::step].astype(float) + .5) * .22


def comparable(saved, incoming):
    if min(len(saved), len(incoming)) < 150:
        return False
    # Use both directions and require returns distributed around the chair.
    for reference, candidates in ((saved, incoming), (incoming, saved)):
        yaw = np.arctan2(reference[:, 1], reference[:, 0])
        sectors = np.histogram(yaw, bins=np.linspace(-math.pi, math.pi, 9))[0]
        if np.count_nonzero(sectors >= 10) < 6:
            return False
        distance, _ = cKDTree(candidates).query(reference)
        if np.median(distance) > .23 or np.mean(distance <= .40) < .78:
            return False
    return True


def read_parked(path, map_key):
    try:
        if path.stat().st_size > 256_000:
            return None
        data = json.loads(path.read_text())
        if data['map_key'] != map_key or data['version'] != 1:
            return None
        pose = np.asarray(data['pose'], dtype=float)
        cloud = np.asarray(data['cloud'], dtype=float)
        if (pose.shape != (7,) or cloud.ndim != 2 or cloud.shape[1] != 3
                or not 150 <= len(cloud) <= 3500 or not np.isfinite(cloud).all()
                or not np.isfinite(pose).all() or not .99 <= np.linalg.norm(pose[3:]) <= 1.01):
            return None
        return pose, cloud
    except (KeyError, TypeError, ValueError, OSError):
        return None


def save_parked(path: Path, map_key, pose, cloud):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(dict(version=1, map_key=map_key, pose=list(pose),
                           cloud=cloud.round(3).tolist()), stream, separators=(',', ':'), allow_nan=False)
            stream.flush()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)
