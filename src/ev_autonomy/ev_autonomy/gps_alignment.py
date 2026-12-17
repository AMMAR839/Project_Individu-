"""Fit a geographic search hint to the recorded LiDAR route."""

import argparse
from collections import deque
import csv
from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path

import numpy as np


def route_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class GpsAlignment:
    reference: list
    meters_per_degree: list
    rotation: list
    shift: list
    map_bounds: list
    search_radius: float
    trajectory_sha256: str
    p95_residual_m: float
    moving_samples: int

    def project(self, longitude_latitude):
        enu = (np.asarray(longitude_latitude) - self.reference) * self.meters_per_degree
        return enu @ self.rotation + self.shift

    def in_area(self, center):
        low, high = np.asarray(self.map_bounds)
        return bool(np.all(center >= low - self.search_radius)
                    and np.all(center <= high + self.search_radius))

    @classmethod
    def load(cls, json_path, route_path):
        result = cls(**json.loads(Path(json_path).read_text()))
        if result.trajectory_sha256 != route_digest(route_path):
            raise ValueError('GPS alignment belongs to a different LiDAR trajectory')
        return result


class GpsSearchWindow:
    def __init__(self, alignment):
        self.alignment = alignment
        self.fixes = deque(maxlen=15)

    def receive(self, msg, now, single_publisher):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (not single_publisher or msg.status.status < 0 or not -.05 <= now - stamp <= 1.5
                or not abs(msg.longitude) <= 180. or not abs(msg.latitude) <= 90.):
            self.fixes.clear()
        elif not self.fixes or stamp > self.fixes[-1][0]:
            self.fixes.append((stamp, msg.longitude, msg.latitude))

    def estimate(self, now):
        if not self.fixes or not -.05 <= now - self.fixes[-1][0] <= 1.5:
            return None
        nearby = [(lon, lat) for stamp, lon, lat in self.fixes if now - stamp <= 3.]
        if len(nearby) < 5:
            return None
        xy = self.alignment.project(nearby)
        center = np.median(xy, axis=0)
        scatter = float(np.percentile(np.linalg.norm(xy - center, axis=1), 90))
        if not np.isfinite(center).all() or not 0. <= scatter <= 4.:
            return None
        if not self.alignment.in_area(center):
            return None
        return center, scatter



class GpsTrack:
    """GPS-only horizontal constant-velocity estimate in the surveyed map frame."""

    def __init__(self, alignment):
        self.alignment = alignment
        self.window = GpsSearchWindow(alignment)
        self.reset()

    def reset(self):
        self.state = self.cov = self.stamp = None
        self.window.fixes.clear()

    def update(self, msg, now, single_publisher):
        self.window.receive(msg, now, single_publisher)
        if not self.window.fixes:
            self.reset()
            return None
        stamp, lon, lat = self.window.fixes[-1]
        observation = self.alignment.project([lon, lat])
        if not self.alignment.in_area(observation):
            self.reset()
            return None
        if self.stamp is not None and stamp - self.stamp > 1.5:
            self.reset()
            self.window.receive(msg, now, single_publisher)
        # Use an empirical scale when the receiver supplies no covariance.
        # The held-out alignment residual also includes map registration error.
        sigma = max(1., self.alignment.p95_residual_m / 2.45)
        noise = np.eye(2) * sigma**2
        if msg.position_covariance_type in (2, 3):
            horizontal = np.asarray(msg.position_covariance).reshape(3, 3)[:2, :2]
            if np.isfinite(horizontal).all() and np.allclose(horizontal, horizontal.T) and np.min(np.linalg.eigvalsh(horizontal)) >= 0.:
                rotation = np.asarray(self.alignment.rotation)
                noise += rotation.T @ horizontal @ rotation
        if self.state is None:
            seed = self.window.estimate(now)
            if seed is None:
                return None
            self.state = np.r_[seed[0], 0., 0.]
            self.cov = np.diag([noise[0, 0], noise[1, 1], 1., 1.])
        else:
            dt = stamp - self.stamp
            if dt <= 0.:
                return None
            motion = np.eye(4)
            motion[:2, 2:] = np.eye(2) * dt
            accel = np.vstack([np.eye(2) * dt**2 / 2., np.eye(2) * dt])
            predicted = motion @ self.state
            cov = motion @ self.cov @ motion.T + accel @ accel.T
            residual = observation - predicted[:2]
            innovation = cov[:2, :2] + noise
            if residual @ np.linalg.solve(innovation, residual) > 9.21:
                return None
            gain = np.linalg.solve(innovation, cov[:2]).T
            self.state = predicted + gain @ residual
            self.cov = cov - gain @ cov[:2]
        self.stamp = stamp
        return self.state[:2].copy()


def fit_rotation(enu, xy):
    weights = np.ones(len(enu))
    for _ in range(12):
        a = np.average(enu, axis=0, weights=weights)
        b = np.average(xy, axis=0, weights=weights)
        u, _, vt = np.linalg.svd(((enu - a) * weights[:, None]).T @ (xy - b))
        u[:, -1] *= np.linalg.det(u @ vt)
        rotation = u @ vt
        shift = b - a @ rotation
        residual = np.linalg.norm(enu @ rotation + shift - xy, axis=1)
        weights = 1. / np.maximum(1., residual / 1.7)
    return rotation, shift


def prepare(pairs_path, route_path):
    route = np.loadtxt(route_path, ndmin=2)
    with Path(pairs_path).open(newline='') as data:
        rows = np.array([
            (int(row['stamp_ns']) / 1e9, float(row['longitude']), float(row['latitude']))
            for row in csv.DictReader(data) if row['lio_stamp_ns']
        ]).reshape(-1, 3)
    valid = (np.isfinite(rows).all(axis=1) & (rows[:, 0] >= route[0, 0])
             & (rows[:, 0] <= route[-1, 0]) & (np.abs(rows[:, 1]) <= 180)
             & (np.abs(rows[:, 2]) <= 90))
    rows = rows[valid]
    rows = rows[np.argsort(rows[:, 0], kind='stable')]
    xy = np.column_stack([np.interp(rows[:, 0], route[:, 0], route[:, axis]) for axis in (1, 2)])
    # GPS wander while parked must not determine the alignment. Keep only
    # times where the trajectory moved at least 0.25 m in the surrounding 2 s.
    span = np.column_stack([
        np.interp(rows[:, 0] + 1., route[:, 0], route[:, axis])
        - np.interp(rows[:, 0] - 1., route[:, 0], route[:, axis]) for axis in (1, 2)
    ])
    moving = np.linalg.norm(span, axis=1) >= .25
    rows, xy = rows[moving], xy[moving]
    if len(rows) < 40:
        raise ValueError('Too few GPS–LiDAR pairs collected while moving')
    _, keep = np.unique(np.floor((rows[:, 0] - rows[0, 0]) * 2.), return_index=True)
    rows, xy = rows[keep], xy[keep]
    if len(rows) < 40 or np.min(np.ptp(xy, axis=0)) < 10.:
        raise ValueError('GPS–LiDAR pairs must cover a stretch with turns')
    reference = rows[0, 1:]
    latitude = np.deg2rad(reference[1])
    eccentricity_sq = .00669437999014
    factor = 1 - eccentricity_sq * np.sin(latitude)**2
    meters_per_degree = np.pi / 180 * 6378137. * np.array([
        np.cos(latitude) / np.sqrt(factor), (1 - eccentricity_sq) / factor**1.5
    ])
    enu = (rows[:, 1:] - reference) * meters_per_degree
    errors = []
    for block in np.array_split(np.arange(len(rows)), 8):
        train = np.ones(len(rows), dtype=bool)
        train[block] = False
        rotation, shift = fit_rotation(enu[train], xy[train])
        errors.extend(np.linalg.norm(enu[block] @ rotation + shift - xy[block], axis=1))
    p95 = float(np.percentile(errors, 95))
    rotation, shift = fit_rotation(enu, xy)
    return GpsAlignment(
        reference.tolist(), meters_per_degree.tolist(), rotation.tolist(), shift.tolist(),
        [route[:, 1:3].min(axis=0).tolist(), route[:, 1:3].max(axis=0).tolist()],
        max(10., p95), route_digest(route_path), p95, len(rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('gps_pairs', type=Path)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = prepare(args.gps_pairs, args.trajectory)
    with args.output.open('x') as f:
        json.dump(asdict(result), f, indent=2)
        f.write('\n')
    print(f'GPS search hint from {result.moving_samples} moving samples, '
          f'held-out P95 {result.p95_residual_m:.2f} m')
