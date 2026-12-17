"""Supervise rosbag and inspect its status without opening recorded data files."""

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


@contextmanager
def bag_lock(bag):
    """Exclude our offline reader while the recorder (or its child) is alive."""
    path = Path(str(bag) + '.recording.lock')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Bag is busy. Stop recording before checking: ' + str(bag))
        # Do not explicitly unlock: the child inherits this lock for crash safety.
        yield handle


def process_identity(pid):
    """Return Linux process start time, excluding exited/zombie processes."""
    try:
        fields = Path('/proc', str(pid), 'stat').read_text().rsplit(')', 1)[1].split()
        return fields[19] if fields[0] != 'Z' else None
    except (OSError, IndexError):
        return None


def write_status(path, status):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(status, indent=2) + '\n')
    temporary.replace(path)


def inspect_status(bag):
    """Read only the sidecar JSON and process metadata, never MCAP/SQLite."""
    status = json.loads(Path(str(bag) + '.recording.json').read_text())
    alive = process_identity(status['supervisor_pid']) == status['supervisor_start']
    status['supervisor_alive'] = alive
    if status['state'] not in ('completed', 'failed'):
        if not alive:
            status['state'] = 'interrupted'
        elif time.time() - status['heartbeat_unix'] > 5:
            status['state'] = 'unresponsive'
    return status


def record(bag, storage, command, required_topics=()):
    """Keep a status sidecar and forward stop signals for a clean bag close."""
    status_path = Path(str(bag) + '.recording.json')
    log_path = Path(str(bag) + '.recorder.log')
    with bag_lock(bag) as lock:
        if bag.exists() or status_path.exists():
            raise RuntimeError('Output already exists: ' + str(bag))
        status = {'bag': str(bag), 'storage': storage, 'state': 'starting',
                  'ready': False, 'supervisor_pid': os.getpid(),
                  'supervisor_start': process_identity(os.getpid()),
                  'started_at': datetime.now(timezone.utc).isoformat(),
                  'heartbeat_unix': time.time(), 'bytes': 0,
                  'log': str(log_path), 'stop_requested': False,
                  'finalized': False, 'required_topics': list(required_topics),
                  'subscribed_topics': []}
        write_status(status_path, status)
        child = None

        def stop(signum, frame):
            status['stop_requested'] = True
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)

        previous = {sig: signal.signal(sig, stop)
                    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            # A regular log file avoids a blocked pipe if the monitoring terminal closes.
            with log_path.open('wb') as output, log_path.open('r') as log:
                child = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                         stdout=output, stderr=subprocess.STDOUT,
                                         start_new_session=True, pass_fds=(lock.fileno(),))
                status['recorder_pid'] = child.pid
                status['recorder_start'] = process_identity(child.pid)
                last_bytes, last_growth = 0, time.monotonic()
                pending = ''
                while True:
                    pending += log.read()
                    lines = pending.split('\n')
                    pending = lines.pop()
                    for line in lines:
                        print(line, flush=True)
                        for topic in required_topics:
                            if "Subscribed to topic '" + topic + "'" in line:
                                if topic not in status['subscribed_topics']:
                                    status['subscribed_topics'].append(topic)
                        if not required_topics and 'All requested topics are subscribed' in line:
                            status['ready'] = True
                    if required_topics and set(required_topics) <= set(status['subscribed_topics']):
                        status['ready'] = True
                    size = sum(p.stat().st_size for p in bag.glob('*')
                               if p.suffix in ('.mcap', '.db3'))
                    if size > last_bytes:
                        last_growth = time.monotonic()
                    last_bytes = size
                    status.update(bytes=size, heartbeat_unix=time.time(),
                                  seconds_without_growth=time.monotonic() - last_growth)
                    code = child.poll()
                    if code is not None:
                        status.update(recorder_exit_code=code,
                                      finalized=(bag / 'metadata.yaml').is_file())
                        clean = all((status['stop_requested'], status['ready'],
                                     status['finalized'], code in (0, 130, -signal.SIGINT)))
                        status['state'] = 'completed' if clean else 'failed'
                        status['ended_at'] = datetime.now(timezone.utc).isoformat()
                        write_status(status_path, status)
                        print('RECORDER ' + status['state'].upper() + ': ' + str(bag),
                              flush=True)
                        return 0 if clean else 2
                    if status['stop_requested']:
                        status['state'] = 'stopping'
                    elif status['ready'] and status['seconds_without_growth'] > 15:
                        if status['state'] != 'stalled':
                            print('RECORDER WARNING: no file growth for 15 seconds; '
                                  'check sensor input.', flush=True)
                        status['state'] = 'stalled'
                    else:
                        status['state'] = 'recording' if status['ready'] else 'waiting_topics'
                    write_status(status_path, status)
                    time.sleep(1)
        except Exception as error:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    # Leave the child lock held and make the failure explicit.
                    pass
            status.update(state='failed', error=str(error), heartbeat_unix=time.time())
            write_status(status_path, status)
            raise
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='action', required=True)
    start = commands.add_parser('record')
    start.add_argument('--bag', type=Path, required=True)
    start.add_argument('--storage', choices=('mcap', 'sqlite3'), required=True)
    start.add_argument('--required-topic', action='append', default=[],
                       help='Required recorder subscriptions; other topics remain optional')
    start.add_argument('command', nargs=argparse.REMAINDER)
    check = commands.add_parser('status')
    check.add_argument('bag', type=Path)
    args = parser.parse_args()
    bag = args.bag.resolve()
    try:
        if args.action == 'status':
            status = inspect_status(bag)
            print(json.dumps(status, indent=2), flush=True)
            return 0 if status['state'] in ('recording', 'completed') else 2
        command = args.command[1:] if args.command[:1] == ['--'] else args.command
        if not command:
            parser.error('Recorder command is required after --')
        return record(bag, args.storage, command, args.required_topic)
    except (OSError, RuntimeError, ValueError) as error:
        print('RECORDER ERROR: ' + str(error), file=sys.stderr, flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
