"""Prepare a stopped CAN interface before launching controllers; send no frames."""

import json
import os
from pathlib import Path
import subprocess


CONTROL = {'canbus_cmd_vel', 'canbus_cmd_vel_node.py', 'keyboard_manual',
           'keyboard_manual.py', 'joystick_manual', 'joystick_manual.py',
           'joystick_modes', 'joystick_modes.py',
           'uji_kecepatan_bertahap.py', 'uji_pemetaan_voltase_dac.py',
           'uji_remote_firmware_v1.py', 'uji_dac_firmware_v1.py',
           'uji_maju_kursi_1detik.py', 'uji_dua_kanal_dac.py',
           'cansend', 'cangen', 'canplayer'}


def is_controller(args):
    """Inspect executable tokens, never embedded shell/SSH command text."""
    if not args:
        return False
    index = 0
    if Path(args[0]).name.startswith('python'):
        index = 1
        while index < len(args) and args[index] in ('-u', '-B', '-E', '-I', '-s', '-S', '-O', '-OO', '-q'):
            index += 1
        if index == len(args):
            return False
    name = Path(args[index]).name
    tail = args[index + 1:]
    if name in CONTROL:
        return True
    return name == 'ros2' and (
        tail[:3] in (['run', 'canbus_cmd_vel', 'canbus_cmd_vel'],
                     ['run', 'canbus_cmd_vel', 'keyboard_manual'],
                     ['run', 'canbus_cmd_vel', 'joystick_manual']) or
        tail[:3] == ['run', 'canbus_cmd_vel', 'joystick_modes'] or
        tail[:3] in (['launch', 'canbus_cmd_vel', 'joystick_manual.launch.py'],
                     ['launch', 'canbus_cmd_vel', 'joystick_modes.launch.py'],
                     ['launch', 'canbus_cmd_vel', 'manual_mapping.launch.py']))


def active_controllers():
    """The current launch is excluded; other recognized senders block setup."""
    found = []
    for folder in Path('/proc').iterdir():
        if not folder.name.isdigit() or int(folder.name) == os.getpid():
            continue
        try:
            args = [x.decode(errors='replace') for x in
                    (folder / 'cmdline').read_bytes().split(b'\0') if x]
            if is_controller(args):
                found.append(folder.name + ': ' + ' '.join(args))
        except (OSError, ValueError):
            continue
    return found


def read_interface(interface):
    result = subprocess.run(['ip', '-json', '-details', 'link', 'show', interface],
                            check=True, capture_output=True, text=True)
    state, = json.loads(result.stdout)
    if state.get('linkinfo', {}).get('info_kind') != 'can':
        raise RuntimeError(interface + ' bukan interface CAN')
    return state


def check_up(state):
    info = state['linkinfo']['info_data']
    bitrate = info.get('bittiming', {}).get('bitrate', info.get('bittiming_bitrate'))
    if 'UP' not in state['flags'] or bitrate != 250000:
        raise RuntimeError('CAN harus UP pada 250000 bit/s; hentikan pengirim sebelum konfigurasi')
    counters = info.get('berr_counter', {})
    values = [counters.get(key, 0) for key in ('tx', 'rx')]
    if (info.get('state') != 'ERROR-ACTIVE' or
            any(not isinstance(v, int) or not 0 <= v < 96 for v in values)):
        raise RuntimeError('CAN bermasalah; hentikan kendali dan periksa sambungan/catu, '
                           'lalu gunakan scripts/pulihkan_can_jetson.sh bila diperlukan')


def prepare_can(interface):
    """Bring a clean DOWN interface up once; never reset an active/faulted bus."""
    controllers = active_controllers()
    if controllers:
        raise RuntimeError('Sesi kendali lain masih berjalan; akhiri dengan Ctrl+C/Q:\n' +
                           '\n'.join(controllers))
    state = read_interface(interface)
    if 'UP' in state['flags']:
        check_up(state)
        print('CAN sudah UP 250000; konfigurasi dipertahankan. Menunggu readback netral.', flush=True)
        return
    info = state['linkinfo']['info_data']
    counters = info.get('berr_counter', {})
    if info.get('state') != 'STOPPED' or any(counters.get(k, 0) != 0 for k in ('tx', 'rx')):
        raise RuntimeError('CAN DOWN masih menyimpan error; lakukan pemeriksaan/pemulihan manual')
    print('Menyiapkan ' + interface + ' pada 250000 bit/s; tidak mengirim frame CAN.', flush=True)
    prefix = []
    if os.geteuid() != 0:
        print('Jika diminta, masukkan sandi sudo Jetson untuk mengaktifkan interface.', flush=True)
        subprocess.run(['sudo', '-v'], check=True)
        prefix = ['sudo', '-n']
    for settings in (['type', 'can', 'bitrate', '250000', 'loopback', 'off',
                      'listen-only', 'off', 'fd', 'off', 'restart-ms', '0'], ['up']):
        subprocess.run([*prefix, 'ip', 'link', 'set', interface, *settings], check=True)
    check_up(read_interface(interface))
    print('CAN siap. Kendali tetap memerlukan readback netral dan aktivasi LB.', flush=True)
