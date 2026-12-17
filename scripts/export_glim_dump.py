"""Export compact GLIM submaps into their saved world frame, preserving all XYZ."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def read_submap_pose(folder):
    lines = (folder / 'data.txt').read_text().splitlines()
    index = next(i for i, line in enumerate(lines) if line.strip() == 'T_world_origin:')
    matrix = np.array([[float(value) for value in line.split()]
                       for line in lines[index + 1:index + 5]])
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('Invalid submap transform: ' + str(folder))
    if not np.allclose(matrix[3], [0, 0, 0, 1]):
        raise ValueError('Non-homogeneous submap transform: ' + str(folder))
    return matrix


def read_submap(folder, *, pose=None):
    matrix = read_submap_pose(folder) if pose is None else pose
    point_file = folder / 'points_compact.bin'
    if not point_file.stat().st_size or point_file.stat().st_size % 12:
        raise ValueError('Invalid compact point file: ' + str(point_file))
    points = np.fromfile(point_file, dtype='<f4').reshape(-1, 3).astype(float)
    if not np.isfinite(points).all():
        raise ValueError('Nonfinite points: ' + str(point_file))
    # Same transform as GlobalMapping::export_points(); no pitch adjustment or Z projection.
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def export_dump(dump, output):
    """Export a completed native dump without overwriting previous map files."""
    folders = sorted(path.parent for path in dump.glob('[0-9]*/points_compact.bin'))
    if not folders:
        raise RuntimeError('No compact submaps found')
    if output.exists():
        raise RuntimeError('Refusing to overwrite an existing PCD')
    count = sum((folder / 'points_compact.bin').stat().st_size // 12 for folder in folders)
    output.parent.mkdir(parents=True, exist_ok=True)
    partial = output.with_name(output.name + '.partial')
    with partial.open('x') as stream:
        stream.write('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n'
                     'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                     f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                     f'POINTS {count}\nDATA ascii\n')
        for folder in folders:
            np.savetxt(stream, read_submap(folder), fmt='%.7g')
    partial.rename(output)
    report = {'source': str(dump), 'output': str(output), 'points': count,
              'submaps': len(folders), 'z_forced_flat': False,
              'transform': 'T_world_origin from each saved submap data.txt',
              'sha256': hashlib.sha256(output.read_bytes()).hexdigest()}
    output.with_suffix('.export.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dump', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(json.dumps(export_dump(args.dump, args.output), indent=2))


if __name__ == '__main__':
    main()
