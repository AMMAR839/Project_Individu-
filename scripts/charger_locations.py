"""Validate and persist the charger annotations for one campus map revision."""

import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

from ev_autonomy.campus_destinations import CAMPUS_FOOTPRINT
from ev_autonomy.map_assets import file_sha256, read_occupancy
from ev_autonomy.recorded_route import footprint_is_free


class ChargerLocations:
    def __init__(self, path, map_directory, map_sha):
        self.path = Path(path)
        grid, metadata = read_occupancy(map_directory)
        if file_sha256(Path(map_directory) / metadata['image']) != map_sha:
            raise ValueError('Peta charger berbeda dari revisi dashboard.')
        self.obstacles = grid != 254
        self.origin = np.asarray(metadata['origin'][:2])
        self.resolution = metadata['resolution']
        self.map_sha = map_sha

    def empty(self):
        return {'version': 1, 'frame': 'map', 'map_sha256': self.map_sha, 'chargers': []}

    def validate(self, data):
        if (not isinstance(data, dict) or data.get('version') != 1 or data.get('frame') != 'map'
                or data.get('map_sha256') != self.map_sha or not isinstance(data.get('chargers'), list)
                or len(data['chargers']) > 40):
            raise ValueError('Data charger harus cocok dengan peta aktif (maksimal 40 titik).')
        result = self.empty()
        ids, labels = set(), set()
        for point in data['chargers']:
            if not isinstance(point, dict):
                raise ValueError('Format titik charger tidak valid.')
            key, label, pose = (point.get(field) for field in ('id', 'label', 'goal'))
            if (not isinstance(key, str) or not 1 <= len(key) <= 64 or not key.isascii()
                    or not all(c.isalnum() or c in '-_' for c in key) or key in ids
                    or not isinstance(label, str) or not 1 <= len(label.strip()) <= 60
                    or label.strip().casefold() in labels or any(ord(c) < 32 for c in label)):
                raise ValueError('Nama dan ID charger harus unik dan valid.')
            if (not isinstance(pose, list) or len(pose) != 3
                    or not all(type(v) in (int, float) and -10000 <= v <= 10000 for v in pose)
                    or abs(pose[2]) > math.pi):
                raise ValueError(f'Koordinat atau arah {label} tidak valid.')
            if not footprint_is_free(self.obstacles, self.origin, self.resolution,
                                     np.asarray(pose[:2]), pose[2], CAMPUS_FOOTPRINT):
                raise ValueError(f'Tapak kursi di {label} menyentuh sel tertutup atau belum terpetakan.')
            ids.add(key)
            labels.add(label.strip().casefold())
            result['chargers'].append({'id': key, 'label': label.strip(), 'goal': pose})
        return result

    def load(self):
        try:
            return self.validate(json.loads(self.path.read_text()))
        except FileNotFoundError:
            return self.empty()

    def save(self, data):
        result = self.validate(data)
        temporary = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent, delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
                stream.write('\n')
            os.replace(temporary, self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        return result
