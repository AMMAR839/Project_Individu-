"""Save through a single live SLAM backend and verify fresh nonempty output files."""

from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path

from mapping_processes import find_mapping_processes


OUTPUT_NAMES = ('map.pcd', 'pose_graph.g2o')


def file_state(path):
    """Compare filesystem states, not rounded filesystem time with the wall clock."""
    try:
        stat = path.stat()
    except FileNotFoundError:
        return None
    return (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)


def verify_outputs(folder, previous=None):
    """Validate artifacts; when previous is supplied, require both to be rewritten."""
    files = {}
    for name in OUTPUT_NAMES:
        path = folder / name
        state = file_state(path)
        if state is None or not path.is_file():
            raise RuntimeError('Map save returned without writing: ' + str(path))
        if not state[2]:
            raise RuntimeError('Output is empty: ' + str(path))
        if previous is not None and state == previous[name]:
            raise RuntimeError('Output was not updated: ' + str(path))
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        if file_state(path) != state:
            raise RuntimeError('Output changed during verification: ' + str(path))
        files[name] = {'path': str(path), 'bytes': state[2], 'sha256': digest.hexdigest()}
    with (folder / 'map.pcd').open('rb') as stream:
        points = 0
        data = None
        for line in stream:
            if line.startswith(b'POINTS '):
                points = int(line.split()[1])
            if line.startswith(b'DATA '):
                data = line.split()[1]
                break
        if points <= 0 or data not in (b'ascii', b'binary', b'binary_compressed'):
            raise RuntimeError('Saved PCD has no valid point header.')
        if not stream.read(1):
            raise RuntimeError('Saved PCD has no point data.')
    files['map.pcd']['points'] = points
    vertices = set()
    edges = []
    fixed = set()
    for line in (folder / 'pose_graph.g2o').read_text().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith('#'):
            continue
        if fields[0] == 'VERTEX_SE3:QUAT':
            if len(fields) != 9 or int(fields[1]) in vertices:
                raise RuntimeError('Saved graph has an invalid or duplicate vertex.')
            vertices.add(int(fields[1]))
        elif fields[0] == 'EDGE_SE3:QUAT':
            edges.append((int(fields[1]), int(fields[2])))
        elif fields[0] == 'FIX':
            fixed.add(int(fields[1]))
    if not vertices or 0 not in fixed or not fixed <= vertices:
        raise RuntimeError('Saved graph has no vertices or no fixed initial pose.')
    neighbors = {vertex: set() for vertex in vertices}
    for a, b in edges:
        if a not in vertices or b not in vertices:
            raise RuntimeError('Saved graph references a missing vertex.')
        neighbors[a].add(b)
        neighbors[b].add(a)
    visited = {0}
    pending = [0]
    while pending:
        for neighbor in neighbors[pending.pop()] - visited:
            visited.add(neighbor)
            pending.append(neighbor)
    if visited != vertices:
        raise RuntimeError('Saved graph contains disconnected poses.')
    files['pose_graph.g2o'].update(vertices=len(vertices), edges=len(edges), connected=True)
    return files


def main():
    """Locate the backend before contacting ROS; an Empty reply alone is insufficient."""
    from live_lidar_imu import active_session, request_save
    if active_session() is not None:
        try:
            return request_save()
        except (OSError, RuntimeError, ValueError) as error:
            print('MAP SAVE FAILED: ' + str(error), flush=True)
            return 2
    backends = [p for p in find_mapping_processes()
                if p['executable'] == 'graph_based_slam_node']
    if len(backends) != 1:
        print(f'Save refused: expected one SLAM backend, found {len(backends)}.', flush=True)
        for backend in backends:
            print(f"PID {backend['pid']}: {backend['cwd']}", flush=True)
        return 2
    backend = backends[0]
    folder = Path(backend['cwd'])
    os.environ.update(ROS_DOMAIN_ID=backend['ros_domain_id'],
                      ROS_LOCALHOST_ONLY=backend['ros_localhost_only'])
    import rclpy
    from std_srvs.srv import Empty
    rclpy.init()
    node = rclpy.create_node('save_mapping_verified')
    try:
        client = node.create_client(Empty, '/map_save')
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError('Map save service unavailable.')
        previous = {name: file_state(folder / name) for name in OUTPUT_NAMES}
        future = client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=60)
        if not future.done() or future.result() is None:
            raise RuntimeError('Map save service did not finish.')
        files = verify_outputs(folder, previous)
        report = {'saved_at': datetime.now(timezone.utc).isoformat(), 'backend': backend,
                  'folder': str(folder), 'files': files}
        (folder / 'save_verified.json').write_text(json.dumps(report, indent=2) + '\n')
        Path('/tmp/ev_ws_manual_mapping_live.path').write_text(str(folder) + '\n')
        print('MAP SAVED AND VERIFIED: ' + str(folder), flush=True)
        print(json.dumps(files, indent=2), flush=True)
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print('MAP SAVE FAILED: ' + str(error), flush=True)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
