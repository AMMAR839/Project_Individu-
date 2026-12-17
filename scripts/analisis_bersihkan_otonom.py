#!/usr/bin/env python3
"""Summarize Jetson AUTO trials before removing their diagnostic files."""

import argparse
from bisect import bisect_right
from collections import Counter
from contextlib import nullcontext
import csv
import json
import math
from pathlib import Path
import re
import shutil
from time import time

from mapping_recording import bag_lock, process_identity


ROOT = Path(__file__).resolve().parents[1]
LOG_DIR = ROOT / 'firmware' / 'diagnosis_logs'
BAG_DIR = ROOT / 'bags'
LOG_NAME = re.compile(r'uji_lokalisasi_\d{8}_\d{6}_[a-zA-Z0-9]+\.log')
TRIAL_NAME = re.compile(r'uji_otonom_\d{8}_\d{6}_\d{6}')
EVENTS = {
    'rute_ditemukan': 'Nav2 planned ',
    'start_lethal': 'Starting point in lethal space',
    'start_margin': 'MANUAL_V2_FREE_COSTMAP_MARGIN',
    'costmap_terlambat': 'AUTO mencabut perintah pada posisi kursi (WAITING_FOR_COSTMAP)',
    'tf_cloud_dibuang': 'earlier than all the data in the transform cache',
    'glim_input_basi': 'GLIM discarded stale LiDAR cloud',
    'gap_lidar_imu': 'large time difference between points and imu',
    'approach': 'Robot to approach',
    'dwb_tanpa_trajectory': 'No valid trajectories out of',
    'netral_auto': 'AUTO menahan gerak pada netral',
    'can_tx_warning': 'NEUTRAL LATCHED: CAN error frame: CONTROLLER, TX_WARNING',
    'netral_tidak_terkonfirmasi': 'Final neutral readback=False',
    'disk_rendah': 'Ruang disk rendah',
    'sampai_tujuan': 'Reached the goal!',
    'perintah_mundur': 'AUTO mengirim perintah mundur',
    'cmd_di_bawah_kalibrasi': 'di bawah kalibrasi; kanal maju/mundur netral',
}
COMMAND_TOPICS = {'/navigation/controller_velocity', '/navigation/collision_checked',
                  '/autonomy/normalized_demand', '/cmd_vel_selected'}


def summarize_log(path):
    counts = Counter()
    with path.open(errors='replace') as source:
        for line in source:
            for key, message in EVENTS.items():
                if message in line:
                    counts[key] += 1
    return dict(counts)


def summarize_drive_frames(trial):
    """Attribute observed command frames to the last recorded control mode."""
    events = trial / 'events.csv'
    frames = trial / 'can_frames.jsonl'
    if not events.is_file() or not frames.is_file():
        return None
    with events.open(newline='') as source:
        modes = sorted((int(row['receipt_monotonic_ns']), row['value'])
                       for row in csv.DictReader(source) if row['topic'] == '/control/mode')
    stamps = [stamp for stamp, _ in modes]
    summary = {}
    with frames.open() as source:
        for line in source:
            frame = json.loads(line)
            if (frame.get('id') != 0x0CF11E00 or frame.get('error') or frame.get('remote')
                    or not frame.get('b_hex')):
                continue
            index = bisect_right(stamps, frame['receipt_monotonic_ns']) - 1
            mode = modes[index][1] if index >= 0 else 'MODE_BELUM_TEREKAM'
            counts = summary.setdefault(mode, {'frames': 0, 'maju': 0, 'b_max': 0})
            code = int(frame['b_hex'], 16)
            counts['frames'] += 1
            counts['maju'] += int(code > 0x07FF)
            counts['b_max'] = max(code, counts['b_max'])
    for counts in summary.values():
        counts['b_max'] = f"0x{counts['b_max']:04X}"
    return summary


def summarize_trial(trial):
    result_file = trial / 'result.json'
    if not result_file.is_file():
        result_file = trial / 'status.json'
    result = json.loads(result_file.read_text())
    if (result.get('trial') != 'otonom' or Path(result['folder']).resolve() != trial
            or result.get('state') not in ('completed', 'failed')):
        raise ValueError('Status final tidak cocok dengan sesi')
    for role in ('supervisor', 'recorder'):
        pid, start = result.get(f'{role}_pid'), result.get(f'{role}_start')
        if pid and start and process_identity(pid) == start:
            raise ValueError(f'Proses {role} masih aktif')
    directions = {}
    commands = trial / 'commands.csv'
    if commands.is_file():
        with commands.open(newline='') as source:
            for row in csv.DictReader(source):
                if row['topic'] not in COMMAND_TOPICS or not row['linear_x']:
                    continue
                speed = float(row['linear_x'])
                if not math.isfinite(speed):
                    continue
                counts = directions.setdefault(row['topic'], Counter())
                counts['mundur' if speed < 0 else 'maju' if speed > 0 else 'nol'] += 1
    return {
        'state': result['state'], 'mcap_final': result.get('finalized'),
        'errors': result.get('errors'), 'can': result.get('can_counts'),
        'arah_perintah': directions, 'dac_b_per_mode': summarize_drive_frames(trial),
    }


def open_file_ids():
    identities = set()
    for pid in Path('/proc').iterdir():
        if not pid.name.isdecimal():
            continue
        try:
            for fd in (pid / 'fd').iterdir():
                try:
                    info = fd.stat()
                    identities.add((info.st_dev, info.st_ino))
                except FileNotFoundError:
                    continue
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    return identities


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--semua', action='store_true', help='All closed AUTO logs and trial bags')
    selection.add_argument('--log', type=Path, help='One closed launcher log')
    selection.add_argument('--bag', type=Path, help='One closed uji_otonom session directory')
    parser.add_argument('--hapus', action='store_true', help='Remove the summarized files')
    args = parser.parse_args()
    if args.log:
        path = args.log.absolute()
        if path.parent != LOG_DIR or not LOG_NAME.fullmatch(path.name):
            parser.error('--log must be a generated AUTO launcher log in the workspace')
        targets = [path]
    elif args.bag:
        path = args.bag.absolute()
        if path.parent != BAG_DIR or not TRIAL_NAME.fullmatch(path.name):
            parser.error('--bag must be a uji_otonom session directory in the workspace bags folder')
        targets = [path]
    else:
        targets = sorted(LOG_DIR.glob('uji_lokalisasi_*.log')) + sorted(BAG_DIR.glob('uji_otonom_*'))
    if LOG_DIR.resolve() != LOG_DIR or BAG_DIR.resolve() != BAG_DIR:
        parser.error('Diagnostic or bags directory is a symbolic link')
    opened = open_file_ids()
    totals = Counter()
    before = shutil.disk_usage(ROOT).free
    for path in targets:
        if path.is_symlink():
            continue
        try:
            info = path.stat()
            if (info.st_dev, info.st_ino) in opened:
                raise ValueError('File masih dibuka')
            if args.semua and time() - info.st_mtime < 120:
                raise ValueError('Baru berubah dalam dua menit terakhir')
            if LOG_NAME.fullmatch(path.name) and path.is_file():
                summary = summarize_log(path)
                print(path.name, json.dumps(summary), flush=True)
                totals.update(summary)
                if args.hapus:
                    path.unlink()
                    totals['log_dihapus'] += 1
            elif TRIAL_NAME.fullmatch(path.name) and path.is_dir():
                with (bag_lock(path / 'bag') if args.hapus else nullcontext()):
                    print(path.name, json.dumps(summarize_trial(path)), flush=True)
                    if args.hapus:
                        shutil.rmtree(path)
                        totals['bag_dihapus'] += 1
        except (OSError, ValueError, RuntimeError, KeyError) as exc:
            totals['dilewati'] += 1
            print(f'DILEWATI {path.name}: {exc}', flush=True)
    print('RINGKASAN', json.dumps(dict(totals)), flush=True)
    if args.hapus:
        print(f'RUANG BEBAS BERTAMBAH {(shutil.disk_usage(ROOT).free - before) / 1024**3:.2f} GiB')
    return int(bool(totals['dilewati']))


if __name__ == '__main__':
    raise SystemExit(main())
