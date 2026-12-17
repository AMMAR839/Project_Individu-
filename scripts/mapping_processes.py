"""Locate live mapping processes without relying on a mutable session pointer."""

from pathlib import Path
import os


def find_mapping_processes(proc_root=Path('/proc')):
    """Return exact executables and launch processes belonging to the current user."""
    result = []
    for process in proc_root.iterdir():
        if not process.name.isdigit():
            continue
        try:
            if process.stat().st_uid != os.getuid():
                continue
            args = [part.decode(errors='replace') for part in
                    (process / 'cmdline').read_bytes().split(b'\0') if part]
            if not args:
                continue
            executable = Path(args[0]).name
            is_launch = all((executable.startswith('python'),
                             'manual_mapping.launch.py' in args))
            if not is_launch and executable not in (
                    'scanmatcher_node', 'graph_based_slam_node', 'livox_ros_driver2_node',
                    'glim_rosnode', 'glim_rosbag'):
                continue
            environment = dict(item.split('=', 1) for item in
                               (process / 'environ').read_bytes().decode(
                                   errors='replace').split('\0') if '=' in item)
            result.append({'pid': int(process.name), 'executable': executable,
                           'cwd': str((process / 'cwd').resolve()),
                           'ros_domain_id': environment.get('ROS_DOMAIN_ID', '0'),
                           'ros_localhost_only': environment.get('ROS_LOCALHOST_ONLY', '0')})
        except (OSError, ProcessLookupError):
            continue
    return result


if __name__ == '__main__':
    import sys
    processes = find_mapping_processes()
    if processes:
        print('Mapping is already running. Save and stop that session first.', file=sys.stderr)
        for process in processes:
            print(f"PID {process['pid']}: {process['executable']} in {process['cwd']}",
                  file=sys.stderr)
        raise SystemExit(2)
