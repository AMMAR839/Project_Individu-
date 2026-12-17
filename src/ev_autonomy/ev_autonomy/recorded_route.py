"""Load a short audited recorded path and check physical clearance in its map."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml

from .map_assets import is_lingkar_teknik_manual_v2, read_occupancy


# The six short routes already distributed with Lingkar Teknik share V2's
# coordinates. Recheck their footprints on V2, including between poses.
LINGKAR_TEKNIK_SHORT_ROUTES_SHA256 = (
    '98fe87308678e535ac46e075f250530030b1b958b7b6ba62a07084a25f2fed0d'
)
SGLC_ROUTES_SHA256 = '47618b307b7f65a0598fa58f3dd2e093909db3184469bb82a945b3c6e3f4f3ff'
SGLC_ASCENT_ROUTES = ('naik', 'naik-dteti', 'ke-sglc')
SGLC_CORRECTED_ROUTES = (*SGLC_ASCENT_ROUTES, 'dalam')
SGLC_CORRECTED_ROUTES_SHA256 = '0af7331767001583d7e07d9059051def8bf41a4e6e40bafde60151be077d8e26'
# The indoor route is longer than the requested first stop.  Keep the full
# route in the audited JSON, but expose a deterministic target two metres from
# the mapped doorway for the automatic "go to SGLC" mission.
SGLC_INDOOR_TARGET_DISTANCE_M = 2.0


def sglc_route_file(config_dir, route_name):
    name = 'rute_uji_sglc_naik.json' if route_name in SGLC_CORRECTED_ROUTES else 'rute_uji_sglc.json'
    return Path(config_dir) / name


def wrapped(angle):
    return (angle + np.pi) % (2. * np.pi) - np.pi


def trim_poses_at_distance(poses, distance_m):
    """Return a dense prefix ending at ``distance_m`` along a pose path.

    The source path remains unchanged and is still hash/audit checked.  This
    only chooses the first indoor stopping point for the two-stage mission,
    interpolating both position and wrapped heading at the requested distance.
    """
    path = np.asarray(poses, dtype=float)
    if (path.ndim != 2 or path.shape[1] != 3 or len(path) < 2
            or not np.isfinite(path).all() or not math.isfinite(distance_m)
            or distance_m < 0.):
        raise ValueError('Invalid pose path or target distance')
    if distance_m == 0.:
        return path[:1].copy()
    step = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    cumulative = np.r_[0., np.cumsum(step)]
    if distance_m >= cumulative[-1]:
        return path.copy()
    end = int(np.searchsorted(cumulative, distance_m))
    end = max(1, min(end, len(path) - 1))
    span = cumulative[end] - cumulative[end - 1]
    fraction = 0. if span <= 1e-12 else (distance_m - cumulative[end - 1]) / span
    target = path[end - 1].copy()
    target[:2] += fraction * (path[end, :2] - path[end - 1, :2])
    target[2] += fraction * wrapped(path[end, 2] - path[end - 1, 2])
    return np.vstack((path[:end], target))


def path_to_clicked_position(path, xy):
    """Project a clicked XY onto the audited path and return its prefix and offset."""
    steps = np.diff(path[:, :2], axis=0)
    squared_lengths = np.einsum('ij,ij->i', steps, steps)
    projections = np.einsum('ij,ij->i', xy - path[:-1, :2], steps)
    fractions = np.clip(np.divide(projections, squared_lengths,
                                  out=np.zeros_like(projections), where=squared_lengths > 0.), 0., 1.)
    closest = path[:-1, :2] + fractions[:, None] * steps
    offsets = np.linalg.norm(closest - xy, axis=1)
    i = int(offsets.argmin())
    distance = np.sqrt(squared_lengths[:i]).sum() + fractions[i] * math.sqrt(squared_lengths[i])
    return trim_poses_at_distance(path, distance), float(offsets[i])


def footprint_is_free(grid, origin, resolution, xy, yaw, bounds):
    """Check exact cell overlap with the padded or swept rectangle in bounds."""
    epsilon = 1e-9
    lower, upper = bounds
    half = (upper - lower) * .5
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    center = xy + rotation @ ((lower + upper) * .5)
    extent = np.abs(rotation) @ half
    a, b = np.floor((center - extent - origin - epsilon) / resolution).astype(int)
    d, e = np.floor((center + extent - origin + epsilon) / resolution).astype(int)
    if not (0 <= a <= d < grid.shape[1] and 0 <= b <= e < grid.shape[0]):
        return False
    yy, xx = np.mgrid[b:e + 1, a:d + 1]
    centers = origin + (np.stack((xx, yy), axis=-1) + .5) * resolution
    delta = centers - center
    cell_half = resolution * .5
    # The separating axes are the two map axes and two rectangle axes.
    in_map_axes = (np.abs(delta) <= extent + cell_half + epsilon).all(axis=-1)
    projected_cell = cell_half * (abs(c) + abs(s))
    in_rectangle_axes = (np.abs(delta @ rotation) <= half + projected_cell + epsilon).all(axis=-1)
    mask = in_map_axes & in_rectangle_axes
    return bool(mask.any() and np.all(grid[b:e + 1, a:d + 1][mask] == 0))


def swept_path_is_free(grid, geometry, bounds, poses, spacing=.01):
    """Check the occupied area of the chair between successive path poses."""
    _, _, resolution, ox, oy = geometry
    origin = np.array([ox, oy])
    radius = np.linalg.norm(np.max(np.abs(bounds), axis=0))
    if not footprint_is_free(grid, origin, resolution, poses[0, :2], poses[0, 2], bounds):
        return False
    for start, end in zip(poses, poses[1:]):
        step = end[:2] - start[:2]
        distance, yaw_change = np.linalg.norm(step), wrapped(end[2] - start[2])
        count = max(1, math.ceil(max(distance, abs(yaw_change)) / spacing))
        margin = (distance + radius * abs(yaw_change)) / (2 * count)
        swept = bounds + np.array([[-margin], [margin]])
        for part in np.linspace(0., 1., count + 1):
            if not footprint_is_free(grid, origin, resolution, start[:2] + part * step,
                                     start[2] + part * yaw_change, swept):
                return False
    return True


def recorded_occupancy(directory):
    """Read the map's grid in the same signed format published by Nav2."""
    pixels, meta = read_occupancy(directory)
    if not ((255 - 254)/255 < meta['free_thresh'] < (255 - 205)/255
            < meta['occupied_thresh'] < 1.):
        raise ValueError('Occupancy thresholds must preserve all three map labels')
    grid = np.select([pixels == 254, pixels == 0], [0, 100], default=-1).astype(np.int8)
    geometry = [float(grid.shape[1]), float(grid.shape[0]), float(meta['resolution']),
                *map(float, meta['origin'][:2])]
    if not np.isfinite(geometry).all() or geometry[2] <= 0.:
        raise ValueError('Invalid recorded map geometry')
    return grid, geometry, Path(directory) / meta['image']


def checked_floor_reference(directory, reference):
    """Require scan-based evidence in the same LiDAR reference frame."""
    directory, reference = Path(directory), Path(reference).resolve()
    primary = yaml.safe_load((directory / 'location.yaml').read_text())
    evidence = yaml.safe_load((reference / 'location.yaml').read_text())
    if (reference == directory.resolve() or evidence.get('gray_floor_preview')
            or 'overhead_preview' in evidence
            or evidence.get('projection_floor_source') != 'reprojected_scan_ground_and_separate_visits'):
        raise ValueError('Expected a separate scan-based floor map')
    for field in ('frame_id', 'saved_map_frame', 'map_from_saved_map_translation', 'source_sha256'):
        if field not in primary or primary[field] != evidence.get(field):
            raise ValueError(f'Floor map does not share recording coordinates: {field}')
    return reference


def load_route_parameters(route_file, route_id, directory, config, floor_reference=None):
    """Return ROS parameters for a short path checked against the exact saved map."""
    occupancy, geometry, image = recorded_occupancy(directory)
    profile = yaml.safe_load((Path(directory) / 'location.yaml').read_text())
    manual_v2 = is_lingkar_teknik_manual_v2(directory, profile)
    checked_grid = occupancy
    extra = {}
    if floor_reference and not manual_v2:
        reference = checked_floor_reference(directory, floor_reference)
        floor, floor_geometry, image = recorded_occupancy(reference)
        if geometry != floor_geometry:
            raise ValueError('Floor map grid geometry differs')
        checked_grid = np.where(floor == 0, occupancy, -1)
        extra = {
            'recorded_floor_map_directory': str(reference),
            'recorded_floor_grid_sha256': hashlib.sha256(floor.tobytes()).hexdigest(),
        }
    route_data = Path(route_file).read_bytes()
    spec = json.loads(route_data)
    legacy_v2_route = (manual_v2 and hashlib.sha256(route_data).hexdigest()
                       == LINGKAR_TEKNIK_SHORT_ROUTES_SHA256)
    if not legacy_v2_route and spec.get('map_sha256') != hashlib.sha256(image.read_bytes()).hexdigest():
        raise ValueError('Recorded route does not match this saved map')
    choices = [r for r in spec.get('routes', []) if r.get('id') == route_id]
    if len(choices) != 1:
        raise ValueError('Select one audited short recorded route by ID')
    part = choices[0]
    gap = part.get('ordered_deviation_m')
    if (part.get('nav2_status') != 4 or part.get('matches_recorded_track_0p5m') is not True
            or type(gap) not in (float, int) or not 0. <= gap <= .5):
        raise ValueError('Recorded route has not passed the offline Nav2 check')
    xy = np.asarray(part['reference_xy_m'], dtype=float)
    if (xy.ndim != 2 or xy.shape[1] != 2 or not 3 <= len(xy) <= 200
            or not np.isfinite(xy).all()):
        raise ValueError('Invalid recorded points')
    increments = np.diff(xy, axis=0)
    step = np.linalg.norm(increments, axis=1)
    length = float(step.sum())
    resolution = geometry[2]
    if not (2.5 <= length <= 3.5 and step.max() <= .55 * resolution):
        raise ValueError('Recorded path must be a densely sampled short segment')
    start, finish = np.deg2rad([part['start_yaw_deg'], part['goal_yaw_deg']])
    direction = math.atan2(*(xy[-1] - xy[0])[::-1])
    keep = step >= .015
    bearings = np.arctan2(increments[keep, 1], increments[keep, 0])
    if (not np.isfinite([start, finish]).all() or not keep.any()
            or np.any(np.abs(wrapped(np.r_[start, finish, bearings] - direction)) > .60)):
        raise ValueError('Recorded path headings are not suitable for a short forward trial')
    yaw = start + wrapped(finish - start) * np.r_[0., np.cumsum(step)] / length

    config = yaml.safe_load(Path(config).read_text())
    layer = config['global_costmap']['global_costmap']['ros__parameters']
    planner = config['planner_server']['ros__parameters']['GridBased']
    if planner['allow_unknown'] is not False or layer['track_unknown_space'] is not True:
        raise ValueError('Recorded-route mode requires unknown-space checks')
    footprint = np.asarray(yaml.safe_load(layer['footprint']), dtype=float)
    padding = float(layer['footprint_padding'])
    if (footprint.ndim != 2 or footprint.shape[1] != 2 or len(footprint) < 3
            or not np.isfinite(footprint).all() or not 0. <= padding <= .12):
        raise ValueError('Invalid wheelchair footprint')
    bounds = np.array([footprint.min(axis=0) - padding, footprint.max(axis=0) + padding])
    origin = np.array(geometry[3:])
    radius = np.linalg.norm(np.maximum(abs(bounds[0]), abs(bounds[1])))
    margin = step.max() / 2. + radius * np.max(np.abs(np.diff(yaw))) / 2.
    swept = bounds + np.array([[-margin], [margin]])
    if not all(footprint_is_free(checked_grid, origin, resolution, point, heading, swept)
               for point, heading in zip(xy, yaw)):
        raise ValueError('Recorded path touches unknown or occupied space with the chair footprint')
    return {
        'recorded_poses': np.column_stack((xy, yaw)).ravel().tolist(),
        'recorded_grid_sha256': hashlib.sha256(occupancy.tobytes()).hexdigest(),
        'recorded_grid_geometry': geometry,
        'recorded_footprint_bounds': bounds.ravel().tolist(),
        **extra,
    }


def _reverse_loop_path(path, goals):
    """Reverse a closed loop while keeping its first pose as the start.

    The saved loop is open at the last metre so Nav2 cannot satisfy the goal
    checker immediately at departure.  Keep that convention when reversing:
    start at the original first pose, then visit the saved poses backwards,
    and reverse every heading by pi.
    """
    path = np.asarray(path, dtype=float)
    goals = np.asarray(goals, dtype=float)
    if path.ndim != 2 or path.shape[1] != 3 or len(path) < 3:
        raise ValueError('Invalid loop path')
    if goals.ndim != 2 or goals.shape[1] != 3 or not len(goals):
        raise ValueError('Invalid loop goals')
    reversed_path = np.vstack((path[0], path[:0:-1])).copy()
    reversed_path[:, 2] = np.asarray([wrapped(yaw + np.pi) for yaw in reversed_path[:, 2]])
    reversed_goals = goals[::-1].copy()
    reversed_goals[:, 2] = np.asarray([wrapped(yaw + np.pi) for yaw in reversed_goals[:, 2]])
    return reversed_path, reversed_goals


def loop_parameters(directory, *, reverse=False):
    directory = Path(directory)
    profile = yaml.safe_load((directory / 'location.yaml').read_text())
    # Both audited map revisions share the verified loop's coordinate frame.
    if not (is_lingkar_teknik_manual_v2(directory, profile)
            or is_lingkar_teknik_manual_v2(directory, profile, sglc_corrected=True)):
        raise ValueError('Putaran Teknik memerlukan peta Manual V2 yang terverifikasi')
    source = (directory / 'rute_keliling_nav2/rute_keliling_nav2.json').read_bytes()
    if hashlib.sha256(source).hexdigest() != '6547d61d69d4de4d5eb5c062858ae74cef7ae6c74c39f2121ad7b37e9b573383':
        raise ValueError('Berkas rute keliling berbeda dari rute yang telah diperiksa')
    route = json.loads(source)
    path = np.asarray(route['path_xy_yaw_rad'])
    # Finish just before the starting pose so a closed path cannot immediately
    # satisfy Nav2's goal checker at departure.
    end = np.flatnonzero(np.linalg.norm(path[:, :2] - path[0, :2], axis=1) >= 1.)[-1]
    path = path[:end+1]
    goals = [[*point['xy_m'], math.radians(point['yaw_deg'])] for point in route['waypoints'][1:]]
    goals.append(path[-1].tolist())
    goals = np.asarray(goals, dtype=float)
    if reverse:
        path, goals = _reverse_loop_path(path, goals)
    return {'loop_path_poses': path.ravel().tolist(),
            'loop_goal_poses': goals.ravel().tolist()}


def sglc_controller_overlays(config_dir, route_name):
    config_dir = Path(config_dir)
    base = (config_dir / 'sglc_preview.yaml',)
    if route_name in SGLC_ASCENT_ROUTES:
        return (config_dir / 'sglc_tanjakan.yaml',)
    if route_name == 'dalam':
        return (*base, config_dir / 'sglc_dalam.yaml')
    return base


def dwb_motion_limits(route_limits, dwb_limits):
    """Use the lower of the route limits and the DWB profile limits."""
    return (
        min(route_limits['desired_linear_vel'], dwb_limits['max_vel_x'], dwb_limits['max_speed_xy']),
        min(route_limits['rotate_to_heading_angular_vel'], dwb_limits['max_vel_theta']),
    )


def sglc_drive_parameters(route_file, route_name, directory, config):
    """Load an audited forward SGLC route on the verified map."""
    corrected = route_name in SGLC_CORRECTED_ROUTES
    if not corrected and route_name not in ('tangga', 'putar'):
        raise ValueError('AUTO SGLC requires an audited route')
    directory = Path(directory)
    profile = yaml.safe_load((directory / 'location.yaml').read_text())
    if not is_lingkar_teknik_manual_v2(directory, profile, sglc_corrected=corrected):
        raise ValueError('Rute AUTO SGLC memerlukan peta Manual V2 Lingkar Teknik')
    source = Path(route_file).read_bytes()
    expected_hash = SGLC_CORRECTED_ROUTES_SHA256 if corrected else SGLC_ROUTES_SHA256
    if hashlib.sha256(source).hexdigest() != expected_hash:
        raise ValueError('Rute AUTO SGLC berbeda dari hasil audit')
    spec = json.loads(source)
    route_key = ('naik-dteti' if route_name == 'ke-sglc'
                 and 'naik-dteti' in spec.get('routes', {}) else route_name)
    latest_map = (profile.get('map_revision') == 'nav2_teknik_koreksi_20261215'
                  and is_lingkar_teknik_manual_v2(directory, profile, sglc_corrected=corrected))
    for asset, key in (('map.pgm', 'map_pgm_sha256'), ('map.yaml', 'map_yaml_sha256')):
        if (hashlib.sha256((directory / asset).read_bytes()).hexdigest() != spec[key]
                and not latest_map):
            raise ValueError(f'Rute SGLC berbeda dari aset Manual V2 {asset}')
    poses = np.asarray(spec['routes'][route_key]['poses'], dtype=float)
    if route_key == 'putar':
        # FollowPath would otherwise see the start of the closed path as its goal.
        distance_from_start = np.linalg.norm(poses[:, :2] - poses[0, :2], axis=1)
        end = np.flatnonzero(distance_from_start >= 1.)[-1]
        poses = poses[:end+1]
    occupancy, geometry, _ = recorded_occupancy(directory)
    nav = yaml.safe_load(Path(config).read_text())
    layer = nav['global_costmap']['global_costmap']['ros__parameters']
    footprint = np.asarray(yaml.safe_load(layer['footprint']), dtype=float)
    padding = float(layer['footprint_padding'])
    if corrected:
        local = nav['local_costmap']['local_costmap']['ros__parameters']
        if padding != 0. or local['footprint_padding'] != 0. or local['footprint'] != layer['footprint']:
            raise ValueError('Rute koreksi SGLC memerlukan tapak fisik yang sama dengan padding 0.0 di kedua costmap')
    bounds = np.array([footprint.min(axis=0) - padding, footprint.max(axis=0) + padding])
    sample_spacing = .01 if corrected else .04
    if not swept_path_is_free(occupancy, geometry, bounds, poses, sample_spacing):
        raise ValueError('Tapak rute SGLC menyentuh sel yang belum bebas di Manual V2')
    result = {'recorded_poses': poses.ravel().tolist(),
            # A unified SGLC goal may be selected from anywhere on the
            # Manual V2 map.  Nav2 will first plan a connector to the nearest
            # audited lower landing, then switch to FollowPath for the ramp.
            'recorded_auto_approach': route_name in ('tangga', 'ke-sglc', 'naik'),
            'ramp_entry': route_name == 'naik',
            'recorded_grid_sha256': hashlib.sha256(occupancy.tobytes()).hexdigest(),
            'recorded_grid_geometry': geometry, 'recorded_footprint_bounds': bounds.ravel().tolist()}
    if route_name == 'ke-sglc' and 'naik' in spec.get('routes', {}):
        # The short route is the same audited ramp from its lower landing to
        # P3.  It lets the operator start at either the DTETI approach or the
        # lower landing while preserving the complete static-map checks.
        alternate = np.asarray(spec['routes']['naik']['poses'], dtype=float)
        if not swept_path_is_free(occupancy, geometry, bounds, alternate, sample_spacing):
            raise ValueError('Rute tanjakan alternatif menyentuh sel Manual V2')
        result.update({
            'recorded_alternative_poses': alternate.ravel().tolist(),
            'recorded_route_auto_join': True,
            # Keep both audited variants available to the runtime selector.
            # Additional ramps can be appended here only after their complete
            # paths pass the same footprint/map audit.
            'recorded_route_candidates': [poses.tolist(), alternate.tolist()],
        })
    return result


def sglc_corridor_parameters(config_dir, directory, navigation, approach):
    """Load complete, map-checked access paths and the shared indoor corridor."""
    indoor = sglc_drive_parameters(sglc_route_file(config_dir, 'dalam'), 'dalam',
                                  directory, navigation)['recorded_poses']
    corridor = np.asarray(indoor).reshape(-1, 3)
    grid, geometry, image = recorded_occupancy(directory)
    profile = yaml.safe_load((Path(directory) / 'location.yaml').read_text())
    latest_map = (profile.get('map_revision') == 'nav2_teknik_koreksi_20261215'
                  and is_lingkar_teknik_manual_v2(directory, profile, sglc_corrected=True))
    bounds = np.asarray(approach['recorded_footprint_bounds']).reshape(2, 2)
    spec = json.loads((Path(config_dir) / 'sglc_p3_ke_pintu.json').read_text())
    upper = np.asarray(spec['poses'], dtype=float)
    if ((spec['map_sha256'] != hashlib.sha256(image.read_bytes()).hexdigest() and not latest_map)
            or upper.ndim != 2 or upper.shape[1] != 3 or len(upper) < 3
            or not np.isfinite(upper).all()
            or not np.allclose(upper[-1], corridor[0], atol=1e-7, rtol=0.)
            or not swept_path_is_free(grid, geometry, bounds, upper)):
        raise ValueError('Lintasan P3 ke pintu SGLC tidak lolos pemeriksaan peta')

    access_paths = []
    for route in approach['recorded_route_candidates']:
        ramp = np.asarray(route, dtype=float)
        if (not near_route(upper, ramp[-1, :2], ramp[-1, 2], starting=True)
                or not swept_path_is_free(grid, geometry, bounds, np.vstack((ramp[-2], upper[0])))):
            raise ValueError('Sambungan dari tanjakan ke jalur pintu SGLC tidak valid')
        # Both recorded approaches lead to the same surveyed ramp and doorway.
        access_paths.append(np.vstack((ramp[:-1], upper[:-1], corridor[0])).tolist())
    return {
        'sglc_indoor_poses': indoor,
        'sglc_access_paths_json': json.dumps(access_paths, separators=(',', ':')),
    }


def next_loop_goal(path, goals, current):
    """Find the next waypoint in the saved route's forward order."""
    x, y, yaw = current
    xy = np.array([x, y])
    distance = np.linalg.norm(path[:, :2] - xy, axis=1)
    heading_error = np.abs(wrapped(path[:, 2] - yaw))
    nearby = np.flatnonzero((distance <= 3.) & (heading_error <= math.pi / 3.))
    if not len(nearby):
        return None
    anchor = nearby[np.argmin(distance[nearby] + .5 * heading_error[nearby])]
    waypoint_indices = np.argmin(
        np.linalg.norm(goals[:, None, :2] - path[None, :, :2], axis=2), axis=1)
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    ahead = (goals[:, :2] - xy) @ forward > 0.
    upcoming = np.flatnonzero((waypoint_indices > anchor) & ahead)
    return int(upcoming[0]) if len(upcoming) else None


def near_route(poses, xy, yaw, starting):
    """Require a matched start, then track the corridor and orientation."""
    if starting:
        # The operator's latest physical setup repeatedly stopped 0.20--0.39
        # m before the first audited pose while already pointing along the
        # ramp. Allow that short approach; callers still verify the complete
        # footprint and keep the heading tolerance unchanged.
        return bool(np.linalg.norm(poses[0, :2] - xy) <= .35
                    and abs(wrapped(poses[0, 2] - yaw)) <= .22)
    distances = np.linalg.norm(poses[:, :2] - xy, axis=1)
    closest = int(distances.argmin())
    return bool(distances[closest] <= .22 and abs(wrapped(poses[closest, 2] - yaw)) <= .44)


def ramp_flat_entries(route, grid, geometry, bounds, live):
    """Give the global planner optional aligned approaches upstream of the foot."""
    if grid.shape != live.shape:
        return []
    foot = route[0]
    axis = np.array([math.cos(foot[2]), math.sin(foot[2])])
    distances = np.arange(2., 0., -.25)
    xy = foot[:2] - distances[:, None] * axis
    prefix = np.column_stack((xy, np.full(len(xy), foot[2])))
    occupied = (grid != 0) | (live >= 254)
    origin = np.asarray(geometry[3:])
    entries = []
    for count in (4, 8):
        approach = np.vstack((prefix[-count:], foot))
        col, row = np.floor((approach[:, :2] - origin) / geometry[2]).astype(int).T
        if (np.any(col < 0) or np.any(col >= grid.shape[1])
                or np.any(row < 0) or np.any(row >= grid.shape[0])
                or np.any(live[row, col] >= 253)):
            continue
        if swept_path_is_free(occupied, geometry, bounds, approach, spacing=.025):
            entries.append(np.vstack((prefix[-count:], route)))
    return entries


def ramp_planner_entries(route, current):
    """Offer nearby downstream joins on the same continuous surveyed segment."""
    start = np.asarray(current)
    nearest = int(np.argmin(np.linalg.norm(route[:, :2] - start[:2], axis=1)))
    entries = [route]
    if (np.linalg.norm(route[nearest, :2] - start[:2]) > .55
            or abs(wrapped(route[nearest, 2] - start[2])) > .35):
        return entries
    heading = np.array([math.cos(start[2]), math.sin(start[2])])
    distance = 0.
    next_join = .5
    for i in range(nearest + 1, len(route) - 2):
        distance += np.linalg.norm(route[i, :2] - route[i-1, :2])
        if distance > 2.5 or abs(wrapped(route[i, 2] - start[2])) > .35:
            break
        delta = route[i, :2] - start[:2]
        if distance >= next_join and delta @ heading >= .9 * np.linalg.norm(delta):
            entries.append(route[i:])
            next_join = distance + .5
    return entries


def ramp_lateral_path(route, grid, live, geometry, bounds):
    """Shift the interior of a short ascent, preserving both endpoint poses."""
    if grid.shape != live.shape or len(route) < 4:
        return None
    resolution = geometry[2]
    origin = np.asarray(geometry[3:])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1))]
    if np.any(np.diff(arc) < 1e-4) or arc[-1] < 2.:
        return None
    samples = np.linspace(0., arc[-1], math.ceil(arc[-1] / .05) + 1)
    xy = np.column_stack([np.interp(samples, arc, route[:, i]) for i in (0, 1)])
    yaw = np.interp(samples, arc, np.unwrap(route[:, 2]))
    normal = np.column_stack((-np.sin(yaw), np.cos(yaw)))
    cols, rows = np.floor((xy - origin) / resolution).astype(int).T
    if (np.any(cols < 0) or np.any(cols >= live.shape[1])
            or np.any(rows < 0) or np.any(rows >= live.shape[0])):
        return None
    conflicts = samples[live[rows, cols] >= 253]
    if not conflicts.size:
        return None
    begin = max(0., conflicts[0] - 1.8)
    end = min(arc[-1], conflicts[-1] + 1.8)
    phase = np.clip((samples - begin) / (end - begin), 0., 1.)
    taper = np.sin(np.pi * phase) ** 2
    occupied = (grid != 0) | (live >= 254)
    for offset in (.05, -.05, .10, -.10, .15, -.15, .20, -.20):
        shifted = xy + offset * taper[:, None] * normal
        col, row = np.floor((shifted - origin) / resolution).astype(int).T
        if (np.any(col < 0) or np.any(col >= live.shape[1])
                or np.any(row < 0) or np.any(row >= live.shape[0])
                or np.any(live[row, col] >= 253)):
            continue
        slope = offset * np.pi / (end - begin) * np.sin(2. * np.pi * phase)
        angles = yaw + np.arctan(slope)
        angles[0], angles[-1] = route[0, 2], route[-1, 2]
        lengths = np.linalg.norm(np.diff(shifted, axis=0), axis=1)
        if np.any((np.abs(wrapped(np.diff(angles))) > lengths / 1.55)
                  & ((taper[:-1] + taper[1:]) > 1e-8)):
            continue
        candidate = np.column_stack((shifted, angles))
        if swept_path_is_free(occupied, geometry, bounds, candidate, spacing=.025):
            return candidate
    return None


def ramp_entry_path(route, current, grid, geometry, bounds):
    """Join the surveyed lower ramp with a forward, footprint-checked cubic."""
    start = np.asarray(current)
    heading = np.array([math.cos(start[2]), math.sin(start[2])])
    goals = route[:-2]
    if np.min(np.linalg.norm(route[:, :2] - start[:2], axis=1)) > .55:
        # Before the surveyed start, join the foot of the ramp only. The
        # entire approach curve must still pass the footprint check below.
        axis = np.array([math.cos(route[0, 2]), math.sin(route[0, 2])])
        to_start = route[0, :2] - start[:2]
        lateral = to_start @ np.array([-axis[1], axis[0]])
        if to_start @ axis <= 0. or abs(lateral) > .55:
            return None
        goals = route[:1]
    t = np.linspace(0., 1., 61)[:, None]
    for index, goal in enumerate(goals):
        delta = goal[:2] - start[:2]
        length = np.linalg.norm(delta)
        if not .5 <= length <= 2.5 or delta @ heading < .9 * length:
            continue
        if abs(wrapped(goal[2] - start[2])) > .35:
            continue
        u = length * heading
        v = length * np.array([math.cos(goal[2]), math.sin(goal[2])])
        a, b = u + v - 2*delta, 3*delta - 2*u - v
        tangent = (3*a*t + 2*b)*t + u
        norm = np.linalg.norm(tangent, axis=1)
        if norm.min() < .01:
            continue
        second = 6*a*t + 2*b
        curvature = abs(tangent[:, 0]*second[:, 1] - tangent[:, 1]*second[:, 0]) / norm**3
        if curvature.max() > 1/1.55:
            continue
        xy = start[:2] + ((a*t + b)*t + u)*t
        connector = np.column_stack((xy, np.arctan2(tangent[:, 1], tangent[:, 0])))
        if swept_path_is_free(grid, geometry, bounds, connector):
            return np.vstack((connector[:-1], route[index:]))
    return None


def select_route_suffix(routes, xy, yaw, max_distance=.18, max_heading=.22, join_limits=None):
    """Select a forward suffix when the current pose is on an audited route.

    The selector only joins at a measured waypoint with the same travel
    direction.  It never invents a connector through the map, which keeps the
    Manual V2 footprint checks applicable to the complete path.
    """
    current = np.asarray(xy, dtype=float)
    if current.shape != (2,) or not np.isfinite(current).all() or not math.isfinite(yaw):
        return None
    candidates = []
    for route_index, poses in enumerate(routes):
        poses = np.asarray(poses, dtype=float)
        if poses.ndim != 2 or poses.shape[1] != 3 or len(poses) < 3:
            continue
        distances = np.linalg.norm(poses[:, :2] - current, axis=1)
        headings = np.abs(wrapped(poses[:, 2] - yaw))
        valid = np.flatnonzero((distances <= max_distance) & (headings <= max_heading))
        last_join = len(poses) - 3
        if join_limits is not None:
            last_join = min(last_join, join_limits[route_index])
        for index in valid:
            if index <= last_join:
                candidates.append((float(distances[index] + .25 * headings[index]),
                                   route_index, int(index)))
    if not candidates:
        return None
    _, route_index, index = min(candidates)
    return np.asarray(routes[route_index][index:], dtype=float).copy()
