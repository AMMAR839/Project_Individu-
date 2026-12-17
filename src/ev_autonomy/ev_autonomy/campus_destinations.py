"""Read surveyed campus destinations in the exact Nav2 map frame."""

import json
import math
from pathlib import Path

import numpy as np

from .map_assets import file_sha256, read_occupancy
from .recorded_route import footprint_is_free


CAMPUS_FOOTPRINT = np.array([[-.26, -.33], [.875, .33]])


def load_catalog(catalog_file, map_file, grid, geometry, goal_file=None):
    data = json.loads(Path(catalog_file).read_text())
    height, width = grid.shape
    ox, oy, yaw = geometry['origin']
    if not (data['version'] == 1 and yaw == 0 and data['size'] == [width, height]
            and math.isclose(data['resolution'], geometry['resolution'])
            and math.isclose(data['origin'][0], ox, abs_tol=1e-8)
            and math.isclose(data['origin'][1], oy, abs_tol=1e-8)
            and data['map_sha256'] == file_sha256(map_file)):
        
        raise ValueError('Daftar gedung memakai versi peta yang berbeda.')
    goals = {}
    if goal_file and Path(goal_file).is_file():
        file = json.loads(Path(goal_file).read_text())
        if (file['version'], file['frame'], file['map_sha256']) != (1, 'map', data['map_sha256']):
            raise ValueError('Titik tujuan memakai versi peta yang berbeda.')
        goals = file['goals']
    result = {}
    for building in data['buildings']:
        key = building['id']
        item = dict(building)
        if key in goals:
            pose = goals[key]
            if (len(pose) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)
                    or abs(pose[2]) > math.pi + 1e-6):
                raise ValueError(f'Pose tujuan {key} tidak valid.')
            x, y, _ = pose
            col = math.floor((x - ox) / geometry['resolution'])
            row = math.floor((y - oy) / geometry['resolution'])
            if not (0 <= col < width and 0 <= row < height and grid[row, col] == 254):
                raise ValueError(f'Tujuan {key} berada di luar sel bebas.')
            if not footprint_is_free(grid != 254, np.array([ox, oy]), geometry['resolution'],
                                     np.array([x, y]), pose[2], CAMPUS_FOOTPRINT):
                raise ValueError(f'Tapak kursi di tujuan {key} menyentuh sel tertutup atau belum terpetakan.')
            item['goal'] = pose
        result[key] = item
    if set(goals) - result.keys():
        raise ValueError('Ada ID departemen yang tidak terdaftar.')
    return result


def load_destinations(catalog, folder, goals=None):
    folder = Path(folder)
    grid, metadata = read_occupancy(folder)
    return load_catalog(catalog, folder / metadata['image'], grid, metadata, goals)
