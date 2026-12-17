#!/usr/bin/env bash
# Pemulihan eksplisit CAN0 Orin NX; tidak mengirim frame atau mengubah pinmux.
set -euo pipefail

if (( $# != 0 )); then
    printf 'Pemakaian: sudo bash scripts/pulihkan_can_jetson.sh\n' >&2
    exit 2
fi
if (( EUID != 0 )); then
    printf 'Jalankan: sudo bash scripts/pulihkan_can_jetson.sh\n' >&2
    exit 2
fi
if [[ ! -r /proc/device-tree/model ]] ||
   ! tr -d '\0' < /proc/device-tree/model | grep -q 'Jetson Orin NX'; then
    printf 'Ditolak: skrip ini khusus Jetson Orin NX yang telah diperiksa.\n' >&2
    exit 2
fi
if [[ ! -e /sys/class/net/can0/device ]] ||
   [[ $(basename "$(readlink -f /sys/class/net/can0/device)") != c310000.mttcan ]]; then
    printf 'Ditolak: can0 bukan controller c310000.mttcan yang diharapkan.\n' >&2
    exit 2
fi

# Hentikan dengan Q/Ctrl+C dahulu, termasuk sesi yang sedang P/blocked.
# Skrip tidak menghentikan proses lain atau menganggap roda sudah berhenti.
# Match the CAN executable, not every occurrence of its ROS package name:
# `ros2 launch canbus_cmd_vel imu_mid360.launch.py` is a sensor-only session.
# Keep control launch parents blocked as well as their actual child nodes.
sender_pattern='(^|/|[[:space:]])(uji_kecepatan_bertahap\.py|keyboard_manual(\.py)?|joystick_manual(\.py)?|uji_remote_firmware_v1\.py|uji_pemetaan_voltase_dac\.py|uji_dac_firmware_v1\.py|uji_maju_kursi_1detik\.py|uji_dua_kanal_dac\.py|cansend|cangen|canplayer)([[:space:]]|$)|(^|/)canbus_cmd_vel([[:space:]]|$)|(^|/|[[:space:]])ros2[[:space:]]+(run[[:space:]]+canbus_cmd_vel[[:space:]]+canbus_cmd_vel|launch[[:space:]]+canbus_cmd_vel[[:space:]]+(joystick_manual|manual_mapping)\.launch\.py)([[:space:]]|$)'
if senders=$(pgrep -af -- "$sender_pattern"); then
    printf 'Ditolak: pengirim/sesi kendali masih berjalan. Akhiri dengan Q/Ctrl+C dahulu:\n%s\n' "$senders" >&2
    exit 2
else
    status=$?
    if (( status != 1 )); then
        printf 'Gagal memeriksa proses pengirim CAN.\n' >&2
        exit 2
    fi
fi

# Pastikan interface tetap DOWN bila salah satu langkah pemulihan gagal.
trap 'ip link set can0 down 2>/dev/null || true' ERR
ip link set can0 down
modprobe -r mttcan
modprobe mttcan
ip link set can0 type can bitrate 250000 loopback off listen-only off fd off restart-ms 0
ip link set can0 up
ip -details -statistics link show can0
printf '\nCAN dikonfigurasi ulang tanpa mengirim frame. Balasan netral Nano tetap harus diperiksa sebelum uji gerak.\n'
