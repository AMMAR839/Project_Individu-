#!/usr/bin/env bash
set -eu

dashboard=http://127.0.0.1:8765

if ! systemctl --user start ev-maps.service ||
   ! curl -fsS --retry 5 --retry-connrefused --retry-delay 1 --max-time 2 \
      "$dashboard/data/katalog.json" >/dev/null; then
    notify-send "Navigasi Lingkar Teknik" "Dashboard Jetson belum bisa dibuka."
    exit 1
fi

launcher_dir=$(dirname "$(readlink -f "$0")")
exec /usr/bin/python3 "$launcher_dir/jetson-window.py"
