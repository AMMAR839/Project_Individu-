"""Create a conservative Nav2 map from floor evidence in a saved, level PCD."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import shutil

import numpy as np
import yaml


def file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def ndt_map_file(source):
    """Use the verified binary derivative for NDT, with the original as fallback."""
    source = Path(source)
    binary = source.resolve().with_suffix('.ndt.pcd')
    try:
        manifest = json.loads(binary.with_suffix('.json').read_text())
        if not isinstance(manifest, dict):
            return source
        if ('grid_sha256' in manifest and
                file_sha256(source.with_suffix('.pgm')) != manifest['grid_sha256']):
            return source
        for path, key in ((binary, 'binary_sha256'), (source, 'source_sha256')):
            if file_sha256(path) != manifest.get(key):
                return source
        return binary
    except (OSError, ValueError):
        return source


def is_lingkar_teknik_manual_v2(directory, profile, *, sglc_corrected=False):
    """Recognize the edited grid and its matching Nav2 coordinates."""
    if not profile.get('manual_correction'):
        return False
    directory = Path(directory)
    current_map_hash = hashlib.sha256((directory / 'map.pgm').read_bytes()).hexdigest()
    current_yaml_hash = hashlib.sha256((directory / 'map.yaml').read_bytes()).hexdigest()
    if (profile.get('map_revision') == 'nav2_teknik_koreksi_20261215'
            and current_yaml_hash == 'e612aa8d118535d04cf64c9f114f1958379a15ae098fa2cec1f8202c96041e55'
            and current_map_hash in {
                'b9d18a895d95f1f3da9f9b4b6cdd852cd0e19972c739965b06d0f7d4d00d735b',
                '404bb5c0cba45eab0e7adb0a5abd736e7c8f755361041360c93138a90603ae83',
            }):
        return True
    grid_hash = ('ed7265359a90c828125efe21130e71d7912a2da35e2f33c18cb0e326175c03dd'
                 if sglc_corrected else
                 '6899bb452b53b3fbcb7e1d1d7e6a4746668e0d12617e6f2a5570cc578557d46c')
    return (
        hashlib.sha256((directory / 'map.yaml').read_bytes()).hexdigest()
        == '6f75fb42c7fb42037315893b406ff5dd3427ca2104a632e3b9689d58d8d4f910'
        and hashlib.sha256((directory / 'map.pgm').read_bytes()).hexdigest() == grid_hash
    )


def read_pcd(path):
    """Read scalar XYZ from ASCII or uncompressed float32 PCD."""
    path = Path(path)
    with path.open('rb') as stream:
        header = {}
        for _ in range(100):
            line = stream.readline().decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            header[key] = values
            if key == 'DATA':
                break
        encoding = header.get('DATA')
        if encoding not in (['ascii'], ['binary']):
            raise ValueError('Use an ASCII or uncompressed binary PCD')
        names = header.get('FIELDS', [])
        counts = [int(x) for x in header.get('COUNT', ['1'] * len(names))]
        if len(names) != len(counts) or not {'x', 'y', 'z'} <= set(names) or any(x != 1 for x in counts):
            raise ValueError('PCD must contain scalar XYZ fields')
        count = int(header.get('POINTS', ['0'])[0])
        if encoding == ['binary']:
            if header.get('TYPE') != ['F'] * len(names) or header.get('SIZE') != ['4'] * len(names):
                raise ValueError('Binary PCD must contain float32 fields')
            offset = stream.tell()
            if count < 1 or path.stat().st_size - offset != count * len(names) * 4:
                raise ValueError('PCD header/data dimensions do not match')
            points = np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(count, len(names)))
        else:
            points = np.loadtxt(stream, ndmin=2)
    if count < 1 or points.shape != (count, len(names)):
        raise ValueError('PCD header/data dimensions do not match')
    xyz = points if names == ['x', 'y', 'z'] else points[:, [names.index(k) for k in ('x', 'y', 'z')]]
    if any(not np.isfinite(xyz[i:i+1_000_000]).all() for i in range(0, count, 1_000_000)):
        raise ValueError('PCD contains nonfinite coordinates')
    return xyz


@dataclass(frozen=True)
class Projection:
    resolution: float = .2
    floor_z: float = -1.43
    floor_tolerance: float = .10
    obstacle_min_height: float = .15
    obstacle_max_height: float = 1.5
    padding: float = .5
    max_cells: int = 4_000_000

    def __post_init__(self):
        if not all(math.isfinite(x) for x in (self.resolution, self.floor_z,
                self.floor_tolerance, self.obstacle_min_height,
                self.obstacle_max_height, self.padding)):
            raise ValueError('Projection values must be finite')
        if not (.05 <= self.resolution <= 1. and 0 < self.floor_tolerance < self.obstacle_min_height
                < self.obstacle_max_height <= 3. and self.padding >= 0 and
                type(self.max_cells) is int and self.max_cells > 0):
            raise ValueError('Invalid projection limits')


def project(xyz, config, terrain_poses=None):
    """Return bottom-up grid: 254 floor, 0 obstacle/below-floor, 205 unknown.

    No ray clearing, convex-hull filling, dilation or trajectory corridor is
    inferred from a merged PCD. An obstacle always wins over floor evidence.
    """
    xyz = np.asarray(xyz, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError('Expected finite nonempty Nx3 points')
    r = config.resolution
    origin = np.floor((xyz[:, :2].min(axis=0)-config.padding)/r)*r
    cells = np.floor((xyz[:, :2]-origin)/r).astype(np.int64)
    shape = cells.max(axis=0) + int(math.ceil(config.padding/r)) + 1
    width, height = int(shape[0]), int(shape[1])
    if width * height > config.max_cells:
        raise ValueError('Projected grid exceeds max_cells; inspect map bounds')
    grid = np.full((height, width), 205, dtype=np.uint8)
    relative_height = xyz[:, 2]-config.floor_z
    observed = np.ones(len(xyz), dtype=bool)
    if terrain_poses is not None:
        from scipy.spatial import cKDTree

        path = terrain_poses[:, 1:4]
        flat = cells[:, 1] * width + cells[:, 0]
        unique, point_to_cell = np.unique(flat, return_inverse=True)
        centers = (np.column_stack((unique % width, unique // width)) + .5) * r + origin
        distance, nearest = cKDTree(path[:, :2]).query(centers)
        # The start-floor estimate anchors height. Elsewhere, use the nearby
        # recorded sensor height as a prior and still require actual floor points.
        local_offset = path[nearest, 2] - np.median(path[:10, 2])
        relative_height -= local_offset[point_to_cell]
        observed = distance[point_to_cell] <= 5.
    ground = observed & (np.abs(relative_height) <= config.floor_tolerance)
    obstacle = observed & (((relative_height >= config.obstacle_min_height) &
                            (relative_height <= config.obstacle_max_height)) |
                           (relative_height < -config.floor_tolerance))
    grid[cells[ground, 1], cells[ground, 0]] = 254
    grid[cells[obstacle, 1], cells[obstacle, 0]] = 0
    stats = {'width':width, 'height':height, 'origin':[*map(float, origin), 0.],
             'floor_points':int(ground.sum()), 'obstacle_or_below_floor_points':int(obstacle.sum()),
             'free_cells':int((grid == 254).sum()), 'occupied_cells':int((grid == 0).sum()),
             'unknown_cells':int((grid == 205).sum()),
             'unknown_fraction':float((grid == 205).mean())}
    return grid, stats


def read_occupancy(folder):
    """Load this exporter’s P5 grid bottom-up, paired with its Nav2 metadata."""
    folder = Path(folder)
    metadata = yaml.safe_load((folder/'map.yaml').read_text())
    if metadata['origin'][2] != 0 or metadata['mode'] != 'trinary' or metadata['negate'] != 0:
        raise ValueError('Expected exported unrotated trinary grid')
    with (folder/metadata['image']).open('rb') as stream:
        if stream.readline().strip() != b'P5':
            raise ValueError('Expected exported P5 occupancy image')
        width, height = map(int, stream.readline().split())
        if stream.readline().strip() != b'255':
            raise ValueError('Expected eight-bit occupancy image')
        data = stream.read()
    if width < 1 or height < 1 or len(data) != width * height:
        raise ValueError('Invalid occupancy image dimensions')
    return np.frombuffer(data, dtype=np.uint8).reshape(height, width)[::-1], metadata


def saved_start_floor(source, trajectory):
    """Use the start-floor estimate from the same finalized LiDAR recording."""
    source, trajectory = source.resolve(), trajectory.resolve()
    if source.name != 'map.pcd' or trajectory != source.parent / 'dump/traj_lidar.txt':
        raise ValueError('Pass --floor-z for a map or trajectory outside its saved session.')
    report = json.loads((source.parent / 'save_verified.json').read_text())
    if not isinstance(report, dict):
        raise ValueError('Invalid saved-session report. Pass --floor-z.')
    floor = report.get('map_start_floor_z_estimate_m')
    mount = report.get('lidar_mount')
    if (report.get('state') != 'saved' or type(floor) not in (int, float) or
            not math.isfinite(floor) or not isinstance(mount, dict)):
        raise ValueError('No verified session with a start-floor estimate. Pass --floor-z.')
    return floor, mount


def prepare(source, trajectory, destination, config, label='DTETI', lidar_mount=None,
            terrain=False):
    source, trajectory, destination = map(Path, (source, trajectory, destination))
    source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    points = read_pcd(source)
    poses = np.loadtxt(trajectory, ndmin=2)
    if (poses.shape[1] != 8 or not len(poses) or not np.isfinite(poses).all() or
            np.any(np.diff(poses[:, 0]) <= 0) or
            not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1., atol=.01)):
        raise ValueError('Expected monotonic timestamp XYZ quaternion trajectory')
    grid, stats = project(points, config, terrain_poses=poses if terrain else None)
    destination.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(source, destination/'map.pcd')
    shutil.copyfile(trajectory, destination/'reference_trajectory.txt')
    with (destination/'map.pgm').open('wb') as stream:
        stream.write(f'P5\n{stats["width"]} {stats["height"]}\n255\n'.encode())
        stream.write(grid[::-1].tobytes())
    # Unknown 205 corresponds to occupancy 50/255, slightly above free_thresh.
    # A larger threshold could mistakenly classify all unknown cells as free.
    metadata = {'image':'map.pgm', 'mode':'trinary', 'resolution':config.resolution,
                'origin':stats['origin'], 'negate':0, 'occupied_thresh':.65, 'free_thresh':.196}
    (destination/'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    profile = {'location_id':'dteti', 'label':label, 'frame_id':'map',
               'saved_map_frame':'dteti_saved_map',
               'map_from_saved_map_translation':[0., 0., -config.floor_z],
               'coordinate_system':'local_metric_not_gps', 'pcd':'map.pcd',
               'occupancy_map':'map.yaml', 'reference_trajectory':'reference_trajectory.txt',
               'source_pcd':str(source), 'source_sha256':source_hash,
               'projection':vars(config), 'projection_statistics':stats,
               'floor_height_measured':False, 'navigation_ready':False,
               'coverage':'Recorded local area; not a complete DTETI or FT UGM map',
               'goal_input_topic':'/goal_pose', 'goal_selected_topic':'/dteti/selected_goal',
               'autonomy_request_topic':'/autonomy/requested',
               'limits':['Floor height is an estimate that requires inspection.',
                         'No unobserved region is assumed free.',
                         'Merged PCD lacks per-scan free-space ray observations.',
                         'Reference trajectory is historical sensor pose, not live robot odometry.',
                         'Live localization and calibrated Nav2-to-CAN control are not connected.']}
    if lidar_mount is not None:
        profile['lidar_mount'] = lidar_mount
        profile['projection_floor_source'] = 'stationary_start_estimate'
    if terrain:
        profile['projection_floor_source'] = 'start_anchored_trajectory_height'
        profile['limits'].append('Terrain height near the recorded trajectory is an estimate.')
    (destination/'location.yaml').write_text(yaml.safe_dump(profile, sort_keys=False))
    checksums = {p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                 for p in sorted(destination.iterdir()) if p.is_file()}
    (destination/'checksums.json').write_text(json.dumps(checksums, indent=2)+'\n')
    assert hashlib.sha256(source.read_bytes()).hexdigest() == source_hash
    return profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--trajectory', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--floor-z', type=float,
                        help='Floor Z in the saved map. Defaults to the same session\'s start-floor estimate.')
    parser.add_argument('--resolution', type=float, default=.2)
    parser.add_argument('--terrain', action='store_true',
                        help='Use local floor heights near the recorded trajectory')
    args = parser.parse_args()
    floor, mount = args.floor_z, None
    if floor is None:
        try:
            floor, mount = saved_start_floor(args.pcd, args.trajectory)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    result = prepare(args.pcd, args.trajectory, args.output,
                     Projection(floor_z=floor, resolution=args.resolution), lidar_mount=mount,
                     terrain=args.terrain)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
