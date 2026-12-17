#!/usr/bin/env bash
set -eo pipefail
map_dir=
check_only=false
drive_requested=false
loop_requested=false
loop_reverse=false
recorded_route=
recorded_id=
floor_reference=
localization=
controller=
reverse_preview=false
auto_reverse=false
approach_preview=false
glim_preview=false
sglc_preview=false
auto_sglc_lorong=false
auto_tanjakan=false
sglc_confirm_indoor=false
sglc_test_route=
narrow_passages=false
narrow_preview=false
compress_recording=false
while (( $# )); do
    case "$1" in
        --cek)
            check_only=true
            shift
            ;;
        --gerak)
            drive_requested=true
            shift
            ;;
        --rekam-kompres)
            compress_recording=true
            shift
            ;;
        --pratinjau-mundur)
            reverse_preview=true
            shift
            ;;
        --auto-mundur)
            auto_reverse=true
            shift
            ;;
        --pratinjau-penghindaran)
            approach_preview=true
            shift
            ;;
        --pratinjau-odom-glim)
            glim_preview=true
            shift
            ;;
        --pratinjau-sglc)
            sglc_preview=true
            shift
            ;;
        --auto-sglc-lorong)
            auto_sglc_lorong=true
            shift
            ;;
        --auto-tanjakan)
            auto_tanjakan=true
            auto_sglc_lorong=true
            shift
            ;;
        --pilih-tujuan-sglc)
            auto_sglc_lorong=true
            sglc_confirm_indoor=true
            shift
            ;;
        --celah)
            narrow_passages=true
            shift
            ;;
        --pratinjau-celah)
            narrow_preview=true
            shift
            ;;
        --uji-sglc)
            case "${2-}" in
                putar|tangga|dalam|naik|naik-dteti|ke-sglc|naik-simulasi) sglc_test_route=$2 ;;
                *) echo 'Gunakan --uji-sglc putar|tangga|dalam|naik|naik-dteti|ke-sglc|naik-simulasi.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --controller)
            case "${2-}" in
                rpp|mppi|dwb) controller=$2 ;;
                *) echo 'Gunakan --controller rpp, mppi, atau dwb.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --lokalisasi)
            case "${2-}" in
                gps|lidar) localization=$2 ;;
                *) printf '%s\n' 'Gunakan --lokalisasi gps atau --lokalisasi lidar.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --keliling)
            loop_requested=true
            shift
            ;;
        --keliling-balik)
            loop_requested=true
            loop_reverse=true
            shift
            ;;
        --peta)
            if (( $# < 2 )) || [[ ! -d "$2" ]]; then
                printf 'Gunakan --peta dengan folder peta yang sudah dibuat.\n' >&2
                exit 2
            fi
            map_dir=$(realpath -e -- "$2")
            shift 2
            ;;
        --ulang-jejak)
            if (( $# < 3 )) || [[ ! -f "$2" || ! "$3" =~ ^[1-9][0-9]{0,2}$ ]]; then
                printf 'Gunakan --ulang-jejak FILE_JSON ID_RUAS.\n' >&2
                exit 2
            fi
            recorded_route=$(realpath -e -- "$2")
            recorded_id=$3
            shift 3
            ;;
        --peta-verifikasi)
            if (( $# < 2 )) || [[ -z "$2" ]]; then
                printf 'Gunakan --peta-verifikasi dengan folder hasil scan lantai.\n' >&2
                exit 2
            fi
            floor_reference=$(realpath -m -- "$2")
            shift 2
            ;;
        *)
            printf 'Penggunaan: bash jalankan_uji_lokalisasi.sh [--peta FOLDER] [--keliling | --keliling-balik | --ulang-jejak FILE_JSON ID] [--peta-verifikasi FOLDER] [--lokalisasi gps|lidar] [--controller rpp|mppi|dwb] [--pratinjau-mundur] [--auto-mundur --gerak] [--auto-tanjakan | --auto-sglc-lorong | --pilih-tujuan-sglc] [--pratinjau-penghindaran] [--pratinjau-odom-glim] [--celah | --pratinjau-celah | --pratinjau-sglc | --uji-sglc putar|tangga|dalam|naik|naik-dteti|ke-sglc|naik-simulasi] [--gerak [--rekam-kompres]] [--cek]\n' >&2
            exit 2
            ;;
    esac
done
sglc_goal=false
# One standard driving session accepts both campus and audited SGLC goals.
# Keep the explicitly requested diagnostic sessions available separately.
if [[ "$drive_requested" == true && "$loop_requested" == false && -z "$recorded_route" &&
      -z "$sglc_test_route" && -z "$map_dir" && "$narrow_passages" == false &&
      "$sglc_preview" == false && "$reverse_preview" == false &&
      "$auto_reverse" == false &&
      "$approach_preview" == false && "$glim_preview" == false &&
      "$localization" != gps && ( -z "$controller" || "$controller" == dwb ) ]]; then
    sglc_goal=true
    # The normal physical AUTO session is one unified mission. It connects
    # from the current free pose to the audited ramp, enters SGLC, and stops
    # at the checked indoor distance without requiring a separate flag.
    auto_sglc_lorong=true
    auto_reverse=true
fi
# Explicit SGLC automation must select the unified SGLC goal session even
# when it carries an additional mode flag.
if [[ "$drive_requested" == true && "$auto_sglc_lorong" == true &&
      "$loop_requested" == false && -z "$recorded_route" && -z "$sglc_test_route" &&
      "$localization" != gps ]]; then
    sglc_goal=true
    if [[ "$sglc_confirm_indoor" == false ]]; then
        auto_reverse=true
    fi
fi
sglc_ascent=false
if [[ "$sglc_test_route" == naik || "$sglc_test_route" == naik-dteti || "$sglc_test_route" == ke-sglc ]]; then
    sglc_ascent=true
fi
if [[ -z "$controller" ]]; then
    controller=rpp
    if [[ "$drive_requested" == true ]] &&
        [[ "$loop_requested" == true || "$narrow_passages" == true || "$sglc_goal" == true ||
           "$auto_reverse" == true ||
           ( -n "$sglc_test_route" && "$sglc_test_route" != naik-simulasi ) ]]; then
        controller=dwb
    fi
fi
if [[ "$auto_sglc_lorong" == true && "$sglc_goal" != true ]]; then
    echo '--auto-sglc-lorong memerlukan --gerak dan sesi goal SGLC bawaan.' >&2
    exit 2
fi
if [[ "$auto_sglc_lorong" == true && "$controller" != dwb ]]; then
    echo '--auto-sglc-lorong memakai controller DWB.' >&2
    exit 2
fi
if [[ "$sglc_confirm_indoor" == true ]]; then
    python3 -c 'import tkinter' || {
        echo 'Mode pilih tujuan SGLC memerlukan python3-tk untuk jendela Konfirmasi.' >&2
        exit 2
    }
fi
if [[ "$compress_recording" == true && "$drive_requested" == false ]]; then
    echo 'Gunakan --rekam-kompres bersama --gerak.' >&2
    exit 2
fi
if [[ "$narrow_passages" == true ]] &&
    [[ "$controller" == mppi || -n "$sglc_test_route" || "$sglc_preview" == true ||
       "$reverse_preview" == true || "$approach_preview" == true ]]; then
    echo 'Gunakan --celah dengan RPP atau DWB dan rute tujuan atau waypoint biasa.' >&2
    exit 2
fi
if [[ "$narrow_preview" == true ]] &&
    [[ "$drive_requested" == true || "$narrow_passages" == true || "$controller" == mppi ||
       "$loop_requested" == true || -n "$recorded_route" || -n "$sglc_test_route" ||
       "$sglc_preview" == true || "$reverse_preview" == true || "$approach_preview" == true ]]; then
    echo 'Gunakan --pratinjau-celah untuk perencanaan pada peta dengan RPP atau DWB tanpa CAN.' >&2
    exit 2
fi
if [[ "$sglc_test_route" == naik-simulasi ]]; then
    if [[ "$drive_requested" == true || "$loop_requested" == true || -n "$recorded_route" ||
          -n "$map_dir" || -n "$floor_reference" || -n "$localization" || "$controller" != rpp ||
          "$sglc_preview" == true || "$reverse_preview" == true ||
          "$approach_preview" == true || "$glim_preview" == true ]]; then
        echo 'Gunakan --uji-sglc naik-simulasi sendiri atau dengan --cek.' >&2
        exit 2
    fi
    cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
    replay_dir="$PWD/maps/lingkar_teknik_20261201_220141/review_sglc/replay_naik_sglc"
    if [[ ! -r "$replay_dir/checksums.sha256" ]] ||
        ! (cd -- "$replay_dir" && sha256sum --check --strict --status checksums.sha256); then
        echo 'Paket replay tanjakan SGLC belum tersedia atau isinya berubah.' >&2
        exit 1
    fi
    if [[ "$check_only" == true ]]; then
        echo 'Paket simulasi tanjakan SGLC terverifikasi. Replay memakai odometri virtual tanpa CAN.'
        exit 0
    fi
    exec bash "$replay_dir/cek_naik_sglc_simulasi.sh"
fi
if [[ -n "$sglc_test_route" && "$drive_requested" == false ]]; then
    sglc_preview=true
fi
if [[ "$controller" == dwb && ( "$reverse_preview" == true || "$sglc_preview" == true ) ]]; then
    echo 'Pratinjau mundur dan rute SGLC tetap memakai RPP atau MPPI.' >&2
    exit 2
fi
if [[ "$reverse_preview" == true && "$drive_requested" == true ]]; then
    echo 'Pratinjau mundur hanya untuk perencanaan tanpa CAN.' >&2
    exit 2
fi
if [[ "$auto_reverse" == true && "$drive_requested" == false ]]; then
    echo '--auto-mundur memerlukan --gerak; gunakan --pratinjau-mundur untuk CAN nonaktif.' >&2
    exit 2
fi
if [[ "$auto_reverse" == true && "$reverse_preview" == true ]]; then
    echo 'Pilih --auto-mundur atau --pratinjau-mundur, bukan keduanya.' >&2
    exit 2
fi
if [[ "$auto_sglc_lorong" == true && "$drive_requested" == false ]]; then
    echo '--auto-sglc-lorong memerlukan --gerak.' >&2
    exit 2
fi
if [[ "$auto_sglc_lorong" == true && ( "$sglc_preview" == true ||
      "$loop_requested" == true || -n "$recorded_route" || -n "$sglc_test_route" ||
      "$narrow_passages" == true || "$localization" == gps || -n "$map_dir" ) ]]; then
    echo '--auto-sglc-lorong memakai sesi goal SGLC LiDAR-DWB bawaan; jangan digabung dengan mode lain.' >&2
    exit 2
fi
if [[ "$approach_preview" == true && "$drive_requested" == true ]]; then
    echo 'Pratinjau penghindaran hanya untuk pengujian tanpa CAN.' >&2
    exit 2
fi
if [[ "$glim_preview" == true && ( "$drive_requested" == true || "$localization" == gps ) ]]; then
    echo 'Pratinjau odometri GLIM memerlukan lokalisasi LiDAR dan CAN nonaktif.' >&2
    exit 2
fi
if [[ "$sglc_preview" == true && ( "$drive_requested" == true ||
      "$loop_requested" == true || -n "$recorded_route" ) ]]; then
    echo 'Pratinjau SGLC memakai tujuan RViz dan motor nonaktif.' >&2
    exit 2
fi
if [[ "$drive_requested" == true && -n "$sglc_test_route" ]]; then
    if [[ "$controller" == mppi || "$localization" == gps ||
          "$loop_requested" == true || -n "$recorded_route" ]]; then
        echo 'AUTO SGLC memakai LiDAR–GLIM dan RPP atau DWB, sesuai profil rute.' >&2
        exit 2
    fi
    if [[ "$sglc_ascent" == true && "$controller" != dwb ]]; then
        echo 'AUTO naik SGLC memakai profil DWB.' >&2
        exit 2
    fi
fi
if [[ "$loop_requested" == true && -n "$recorded_route" ]]; then
    printf '%s\n' '--keliling dan --ulang-jejak memilih sesi yang berbeda.' >&2
    exit 2
fi
if [[ -n "$floor_reference" && -z "$recorded_route" ]]; then
    printf '%s\n' '--peta-verifikasi memerlukan satu ruas dari --ulang-jejak.' >&2
    exit 2
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
route_map_dir="$PWD/maps/nav2_teknik_koreksi_20261215"
# These specific tests still use the legacy map's own audited route files.
if [[ "$loop_requested" == true || "$sglc_test_route" == putar || "$sglc_test_route" == tangga ]]; then
    route_map_dir="$PWD/maps/lingkar_teknik_20261201_220141/nav2_manual_v2_sglc_naik"
fi
if ! route_map_dir=$(realpath -e -- "$route_map_dir"); then
    echo 'Paket peta untuk mode yang dipilih belum tersedia.' >&2
    exit 2
fi
preview_map_dir=$PWD/maps/nav2_default
if [[ -z "$map_dir" ]]; then
    if [[ "$drive_requested" == false && "$loop_requested" == false && -z "$recorded_route" &&
          -z "$sglc_test_route" && "$sglc_preview" == false && "$narrow_passages" == false &&
          "$localization" != gps && ( -e "$preview_map_dir" || -L "$preview_map_dir" ) ]]; then
        map_dir=$(realpath -e -- "$preview_map_dir")
    else
        map_dir=$route_map_dir
    fi
fi
if [[ "$drive_requested" == true && "$map_dir" != "$route_map_dir" ]]; then
    printf 'Mode --gerak untuk sesi ini memakai peta statis di %s.\n' "$route_map_dir" >&2
    exit 2
fi
if [[ "$map_dir" == "$route_map_dir" && ! -s "$map_dir/checksums.json" ]]; then
    printf 'Paket peta statis Manual V2 belum tersedia di %s.\n' "$map_dir" >&2
    exit 2
fi
drive_config=
if [[ "$drive_requested" == true ]]; then
    drive_config="$PWD/config/drive_calibration.yaml"
    if [[ ! -s "$drive_config" || ! -r "$drive_config" ]]; then
        printf 'Kalibrasi gerak otonom belum tersedia di %s.\n' "$drive_config" >&2
        exit 2
    fi
fi
localization=${localization:-lidar}
glim_enabled=$glim_preview
if [[ "$drive_requested" == true && "$localization" == lidar ]]; then
    glim_enabled=true
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
source src/ws_livox/install/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
if ! ros2 pkg prefix nav2_smac_planner >/dev/null; then
    printf 'Paket ROS belum tersedia: nav2_smac_planner (ros-humble-nav2-smac-planner).\n' >&2
    exit 2
fi

if [[ "$controller" == mppi ]]; then
    ros2 pkg prefix nav2_mppi_controller >/dev/null
    test -r "$(ros2 pkg prefix --share ev_autonomy)/config/mppi.yaml" || { echo 'Profil MPPI belum terpasang.' >&2; exit 1; }
elif [[ "$controller" == dwb ]]; then
    for package in dwb_core dwb_critics dwb_plugins; do
        if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
            printf 'Paket %s belum tersedia (ros-humble-nav2-dwb-controller).\n' "$package" >&2
            exit 2
        fi
    done
    test -r "$(ros2 pkg prefix --share ev_autonomy)/config/dwb.yaml" || { echo 'Profil DWB belum terpasang.' >&2; exit 1; }
fi
echo "Controller Nav2: $controller"

alignment=
if [[ "$localization" == gps && -f "$map_dir/../gps/gps_to_map_alignment.json" ]]; then
    alignment="$map_dir/../gps/gps_to_map_alignment.json"
fi
if [[ "$localization" == gps && -z "$alignment" ]]; then
    printf '%s\n' 'Lokalisasi GPS memerlukan penyelarasan GPS untuk peta yang dipilih.' >&2
    exit 2
fi
gps_port=${GPS_PORT-/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0}
# The unified LiDAR session may read the compass from the ESP32 serial port.
if [[ "$localization" != gps && "$sglc_goal" != true ]]; then
    gps_port=
elif [[ -n "$gps_port" && ! -r "$gps_port" ]]; then
    printf 'Port GPS belum terbaca: %s.\n' "$gps_port" >&2
    gps_port=
fi
if [[ "$check_only" == false ]]; then
    if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
        desktop_pid=$(pgrep -n -u "$UID" -x gnome-shell || true)
        if [[ -n "$desktop_pid" && -r "/proc/$desktop_pid/environ" ]]; then
            while IFS= read -r -d '' desktop_var; do
                case "$desktop_var" in
                    DISPLAY=*|XAUTHORITY=*) export "$desktop_var" ;;
                esac
            done < "/proc/$desktop_pid/environ"
        fi
        if [[ -z "${DISPLAY:-}" ]] || ! xdpyinfo >/dev/null 2>&1; then
            printf 'RViz tidak dapat mengakses layar. Masuk ke desktop Jetson, lalu jalankan perintah ini lagi.\n' >&2
            exit 1
        fi
    fi
    lock="${XDG_RUNTIME_DIR:-/tmp}/ev-lokalisasi-$UID.lock"
    exec 9>"$lock"
    if ! flock -n 9; then
        printf 'Uji lokalisasi sudah berjalan. Gunakan terminal sesi yang aktif.\n' >&2
        exit 1
    fi
fi

nodes=$(timeout 8s ros2 node list --no-daemon --spin-time 1.5)
conflicts=$(grep -xE '/(livox_lidar_publisher|dteti_map_view|dteti_localization/lidar_localization|navigation_cloud|navigation_goal|navigation_pose|navigation_glim|planner_server|controller_server|behavior_server|bt_navigator|collision_monitor)' <<<"$nodes" || true)
if [[ "$drive_requested" == true ]]; then
    drive_conflicts=$(grep -xE '/(canbus_cmd_vel|joy_node|joystick_manual|joystick_modes)' <<<"$nodes" || true)
    if [[ -n "$drive_conflicts" ]]; then
        conflicts+=$'\n'"$drive_conflicts"
    fi
fi
if [[ -n "$gps_port" ]] && grep -qx '/esp32_gps_node' <<<"$nodes"; then
    conflicts+=$'\n/esp32_gps_node'
fi
if [[ -n "$conflicts" ]]; then
    printf 'Tutup sesi sensor atau navigasi yang aktif sebelum memulai:\n%s\n' "$conflicts" >&2
    exit 1
fi
if map_info=$(LC_ALL=C timeout 8s ros2 topic info /map --no-daemon --spin-time 1.5 2>&1); then
    if ! grep -qx 'Publisher count: 0' <<<"$map_info"; then
        printf 'Tutup penerbit /map yang masih aktif sebelum membuka peta statis.\n%s\n' "$map_info" >&2
        exit 1
    fi
elif [[ "$map_info" != "Unknown topic '/map'" ]]; then
    printf 'Gagal memeriksa penerbit /map.\n%s\n' "$map_info" >&2
    exit 1
fi

python3 - "$map_dir" "$alignment" "$recorded_route" "$recorded_id" "$floor_reference" "$route_map_dir" "$loop_requested" "$localization" "$sglc_preview" "$sglc_test_route" "$drive_requested" "$loop_reverse" "$sglc_goal" "$auto_sglc_lorong" <<'PY'
import json
from pathlib import Path
import sys

from ev_autonomy.gps_alignment import GpsAlignment
from ev_autonomy.gps_navigation import MAX_XY_ERROR_M
from ev_autonomy.map_assets import file_sha256, is_lingkar_teknik_manual_v2
from ev_autonomy.recorded_route import (
    SGLC_CORRECTED_ROUTES, SGLC_INDOOR_TARGET_DISTANCE_M, load_route_parameters,
    loop_parameters, sglc_corridor_parameters, sglc_drive_parameters, sglc_route_file,
    trim_poses_at_distance,
)
from ament_index_python.packages import get_package_share_directory
import yaml

folder = Path(sys.argv[1])
if not (folder / 'checksums.json').is_file():
    raise SystemExit(f'Paket peta belum lengkap di {folder} (checksums.json belum ada).')
checksums = json.loads((folder / 'checksums.json').read_text())
required = {'map.yaml', 'map.pgm', 'map.pcd', 'location.yaml', 'reference_trajectory.txt'}
if not required <= checksums.keys():
    raise SystemExit(f'Aset peta belum lengkap: {folder}')
location = yaml.safe_load((folder / 'location.yaml').read_text())
sglc_goal = sys.argv[13] == 'true'
sglc_route = 'ke-sglc' if sglc_goal else sys.argv[10]
corrected = (sglc_route in SGLC_CORRECTED_ROUTES or
             is_lingkar_teknik_manual_v2(folder, location, sglc_corrected=True))
manual_v2 = is_lingkar_teknik_manual_v2(folder, location, sglc_corrected=corrected)
if (folder == Path(sys.argv[6]) or sys.argv[9] == 'true') and not manual_v2:
    raise SystemExit(f'Peta statis berbeda dari Manual V2 yang terverifikasi: {folder}')
for name, expected in checksums.items():
    if file_sha256(folder / name) != expected:
        raise SystemExit(f'Aset peta berubah: {name}')
if manual_v2 and location.get('map_revision') == 'nav2_teknik_koreksi_20261215':
    print(f'Peta statis Nav2: Teknik · koreksi 15 Desember ({folder / "map.yaml"})')
elif manual_v2:
    revision = ' + koreksi SGLC 9 Desember' if corrected else ''
    print(f'Peta statis Nav2: Lingkar Teknik Manual V2{revision} ({folder / "map.yaml"})')
else:
    print(f'Peta statis Nav2: {folder / "map.yaml"}')
if sys.argv[2]:
    alignment = GpsAlignment.load(sys.argv[2], folder / 'reference_trajectory.txt')
    print(f'Peta memiliki penyelarasan GPS di {folder} (P95 {alignment.p95_residual_m:.2f} m).')
    if sys.argv[8] == 'gps' and not 0. < alignment.p95_residual_m < MAX_XY_ERROR_M:
        print(f'GPS_MAP_ACCURACY: AUTO menunggu penyelarasan yang memenuhi batas posisi {MAX_XY_ERROR_M:.2f} m.')
else:
    print(f'Peta untuk lokalisasi LiDAR siap di {folder}')
if sys.argv[3]:
    config = Path(get_package_share_directory('ev_autonomy')) / 'config/navigation.yaml'
    try:
        load_route_parameters(sys.argv[3], int(sys.argv[4]), folder, config, sys.argv[5])
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan jejak gagal: {exc}') from exc
    print(f'Ruas rekaman {sys.argv[4]} cocok dengan peta dan tapak kursi.')
if sys.argv[7] == 'true':
    try:
        loop_parameters(folder, reverse=sys.argv[12] == 'true')
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan rute keliling gagal: {exc}') from exc
    print('Rute satu putaran Teknik siap direncanakan dari posisi kursi. Tunggu LOOP_READY.')
if sglc_route and (corrected or sys.argv[11] == 'true'):
    config = Path(get_package_share_directory('ev_autonomy')) / 'config'
    try:
        parameters = sglc_drive_parameters(sglc_route_file(config, sglc_route), sglc_route,
                                           folder, config / 'navigation.yaml')
        if sglc_goal:
            indoor = sglc_corridor_parameters(config, folder, config / 'navigation.yaml',
                                              parameters)['sglc_indoor_poses']
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan rute AUTO SGLC gagal: {exc}') from exc
    x, y, _ = parameters['recorded_poses'][:3]
    end_x, end_y, _ = parameters['recorded_poses'][-3:]
    print(f'AUTO SGLC {sglc_route}: mulai ({x:.2f}, {y:.2f}), akhir ({end_x:.2f}, {end_y:.2f}).')
    if sglc_goal:
        print('SGLC: satu tanjakan terverifikasi di peta, dengan pendekatan DTETI dan kaki tanjakan.')
        if sys.argv[14] == 'true':
            x, y, _ = trim_poses_at_distance(list(zip(indoor[::3], indoor[1::3], indoor[2::3])),
                                            SGLC_INDOOR_TARGET_DISTANCE_M)[-1]
            print(f'Target otomatis sekitar 2 m dari pintu SGLC: ({x:.2f}, {y:.2f}).')
        else:
            print('Pilih 2D Goal Pose di lorong SGLC yang dipetakan; AUTO merencanakan lewat tanjakan.')
        print('Tunggu SGLC_START_READY sebelum menekan Y.')
    elif parameters.get('recorded_route_auto_join'):
        print('Mode SGLC terpadu: pose di pendekatan atau kaki tanjakan dipilih otomatis. '
              'Klik 2D Goal Pose bila ingin tujuan lanjutan di SGLC, lalu tunggu '
              'SGLC_START_READY dan tekan Y sekali. Jalur mengikuti tanjakan sampai P3 '
              'sebelum melanjutkan ke goal tersebut.')
    elif parameters['recorded_auto_approach']:
        print('Dari posisi lain, atur 2D Pose Estimate dan tunggu REPLAY_APPROACH_READY. '
              'Jika sudah sejajar di awal, tunggu REPLAY_START_READY.')
    else:
        print('Sejajarkan kursi di awal dan tunggu REPLAY_START_READY.')
PY
if [[ "$check_only" == true ]]; then
    packages=(ev_autonomy ev_costmap_layers livox_ros_driver2 lidar_localization_ros2 nav2_map_server
              nav2_lifecycle_manager nav2_planner nav2_controller
              nav2_regulated_pure_pursuit_controller nav2_bt_navigator nav2_behaviors nav2_collision_monitor
              canbus_cmd_vel rviz2)
    if [[ -n "$gps_port" ]]; then
        packages+=(gps_m100_reader)
        if [[ -r "$gps_port" ]]; then
            printf 'Port GPS tersedia di %s\n' "$gps_port"
        fi
    fi
    if [[ "$drive_requested" == true ]]; then
        packages+=(joy)
    fi
    if [[ "$glim_enabled" == true ]]; then
        packages+=(glim glim_ros)
    fi
    for package in "${packages[@]}"; do
        if ! ros2 pkg prefix "$package" >/dev/null; then
            printf 'Paket ROS belum tersedia: %s\n' "$package" >&2
            exit 2
        fi
    done
    ev_prefix=$(ros2 pkg prefix ev_autonomy)
    if [[ "$sglc_confirm_indoor" == true ]]; then
        test -x "$ev_prefix/lib/ev_autonomy/sglc_goal_dialog" || {
            echo 'Jendela Konfirmasi SGLC belum terpasang. Build paket ev_autonomy.' >&2
            exit 2
        }
        echo 'Mode dua tahap tersedia. Pilih SGLC, lalu konfirmasi tujuan lorong setelah tiba.'
    fi
    if [[ "$narrow_preview" == true ]]; then
        test -r "$ev_prefix/share/ev_autonomy/config/narrow_passage_preview.yaml"
        echo 'Profil pratinjau celah tersedia. Collision Monitor aktif, CAN nonaktif.'
    fi
    if [[ "$approach_preview" == true ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/collision_approach_preview.yaml" ]]; then
            echo 'Profil pratinjau APPROACH belum terpasang.' >&2
            exit 2
        fi
        printf 'Profil pratinjau APPROACH tersedia. CAN nonaktif.\n'
    fi
    if [[ "$narrow_passages" == true ]]; then
        for config in sglc_preview.yaml sglc_dalam.yaml collision_approach.yaml; do
            if [[ ! -r "$ev_prefix/share/ev_autonomy/config/$config" ]]; then
                printf 'Komponen profil celah belum terpasang (%s).\n' "$config" >&2
                exit 2
            fi
        done
        printf 'Profil celah %s tersedia untuk rute pada peta.\n' "${controller^^}"
    elif [[ "$sglc_preview" == true || "$sglc_goal" == true || -n "$sglc_test_route" ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/sglc_preview.yaml" ]]; then
            echo 'Profil SGLC belum tersedia pada paket ev_autonomy di Jetson.' >&2
            exit 2
        fi
        printf 'Profil %s SGLC tersedia.\n' "${controller^^}"
    fi
    if [[ -n "$sglc_test_route" ]]; then
        if [[ ! -x "$ev_prefix/lib/ev_autonomy/sglc_test_path" ]]; then
            echo 'Rute uji SGLC belum tersedia pada paket ev_autonomy di Jetson.' >&2
            exit 2
        fi
        printf 'Rute SGLC siap (%s).\n' "$sglc_test_route"
    fi
    for executable in dteti_map_view navigation_cloud navigation_pose gps_navigation navigation_goal; do
        if [[ ! -x "$ev_prefix/lib/ev_autonomy/$executable" ]]; then
            printf 'Build ev_autonomy pada Jetson belum memuat %s.\n' "$executable" >&2
            exit 2
        fi
    done
    printf 'Berkas peta dan dependensi ROS tersedia.\n'
    if [[ "$drive_requested" == true ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/collision_approach.yaml" ]]; then
            echo 'Profil penghindaran AUTO belum terpasang.' >&2
            exit 2
        fi
        if [[ "$glim_enabled" == true ]]; then
            printf 'AUTO fisik memakai odometri GLIM, koreksi NDT dan Collision Monitor APPROACH.\n'
        fi
        if [[ "$compress_recording" == true ]]; then
            printf 'Perekam memakai kompresi MCAP zstd_fast.\n'
        fi
        speed_profile=$sglc_test_route
        if [[ "$narrow_passages" == true ]]; then speed_profile=dalam; fi
        if [[ "$sglc_goal" == true ]]; then speed_profile=ke-sglc; fi
        python3 - "$drive_config" "$controller" "$speed_profile" "$auto_reverse" \
            "$loop_requested" "$recorded_route" "$sglc_goal" <<'PY'
from hashlib import sha256
from pathlib import Path
from subprocess import CalledProcessError
import math
import sys

from ament_index_python.packages import get_package_share_directory
from canbus_cmd_vel.can_setup import active_controllers, check_up, read_interface
from ev_autonomy.collision_config import collision_monitor_files, collision_monitor_parameters
from ev_autonomy.navigation_goal import checked_drive_curves
from ev_autonomy.recorded_route import dwb_motion_limits, sglc_controller_overlays
from importlib.util import find_spec
import yaml

try:
    calibration = yaml.safe_load(Path(sys.argv[1]).read_text())
    share = Path(get_package_share_directory('canbus_cmd_vel'))
    bridge = share / 'config/joystick_shanwan.yaml'
    if sha256(bridge.read_bytes()).hexdigest() != calibration['bridge_config_sha256']:
        raise ValueError('Hash kalibrasi berbeda dari profil joystick yang terpasang')
    mount = [calibration['mount_translation_m'][axis] for axis in ('x', 'y', 'z')]
    rpy = calibration['mount_rpy_deg']
    if len(rpy) != 3 or not all(type(x) in (float, int) and math.isfinite(x)
                               for x in [*mount, *rpy]):
        raise ValueError('Posisi atau sudut pemasangan LiDAR tidak valid')
    auto_reverse = sys.argv[4] == 'true'
    curves = checked_drive_curves(calibration, allow_reverse=auto_reverse)
    if auto_reverse and curves['reverse'][-1, 0] < .14:
        raise ValueError('Kurva reverse belum mencapai batas minimum AUTO 0.14 m/s')
    print('Format kalibrasi dan hash profil bridge cocok.')
    nav_share = Path(get_package_share_directory('ev_autonomy'))
    nav = yaml.safe_load((nav_share / 'config/navigation.yaml').read_text())
    controller = nav['controller_server']['ros__parameters']
    follow = dict(controller['FollowPath'])
    overlays = sglc_controller_overlays(nav_share / 'config', sys.argv[3]) if sys.argv[3] else ()
    for overlay in overlays:
        params = yaml.safe_load(overlay.read_text())
        follow.update(params['controller_server']['ros__parameters']['FollowPath'])
    speed_floor = float(curves['forward'][0, 0])
    forward = follow['desired_linear_vel']
    turn_limit = follow['rotate_to_heading_angular_vel']
    if sys.argv[2] == 'dwb':
        profile = yaml.safe_load((nav_share / 'config/dwb.yaml').read_text())
        dwb_limits = dict(profile['controller_server']['ros__parameters']['FollowPath'])
        # Keep --cek consistent with dteti_navigation.launch.py.  SGLC
        # ascent overlays also carry the route-specific DWB envelope; without
        # merging them here the check reports the flat-floor 0.410471 m/s cap
        # even though the launched controller uses the measured ramp profile.
        for overlay in overlays:
            params = yaml.safe_load(overlay.read_text())
            dwb_limits.update(params['controller_server']['ros__parameters']['FollowPath'])
        forward, turn_limit = dwb_motion_limits(follow, dwb_limits)
        if forward < speed_floor:
            raise ValueError(f'Batas maju DWB {forward:g} m/s berada di bawah tabel ({speed_floor:g} m/s)')
    if forward > curves['forward'][-1, 0]:
        raise ValueError(f'Permintaan maju {forward:g} m/s melebihi titik pengukuran terakhir')
    turning = turn_limit
    if sys.argv[2] in ('mppi', 'dwb'):
        print(f'{sys.argv[2].upper()} maju 0–{forward:g} m/s, batas belok {turn_limit:g} rad/s. '
              f'Perintah maju di bawah {speed_floor:g} m/s berada di bawah tabel DAC.')
    else:
        approach = follow.get('min_approach_linear_velocity', .05)
        rotate_in_place = follow.get('use_rotate_to_heading', True)
        if rotate_in_place:
            turning = min(turn_limit, follow['max_angular_accel'] / controller['controller_frequency'])
        if min(forward, approach, follow.get('regulated_linear_scaling_min_speed', .25)) < speed_floor:
            raise ValueError(f'Nav2 dapat meminta kecepatan maju di bawah tabel ({speed_floor:g} m/s)')
        turn_mode = 'putar di tempat diizinkan' if rotate_in_place else 'ikuti belokan sambil maju'
        print(f'Nav2 disetel maju {approach:g}–{forward:g} m/s, {turn_mode}. '
              f'Batas bridge untuk belok {turn_limit:g} rad/s.')
    if turning < max(curves[name][0, 0] for name in ('left', 'right')):
        raise ValueError(f'Batas perintah belok {turning:g} rad/s berada di bawah tabel')
    for name in ('spin_left', 'spin_right'):
        if turn_limit < curves[name][0, 0]:
            raise ValueError(f'Batas rotasi {turn_limit:g} rad/s berada di bawah tabel {name}')
    print('AUTO putar di tempat memakai kurva spin_left dan spin_right.')

    free_goals = not (sys.argv[3] or sys.argv[5] == 'true' or sys.argv[6])
    unified = sys.argv[7] == 'true' and auto_reverse
    collision_files = collision_monitor_files(nav_share / 'config', approach=True,
        sglc=bool(sys.argv[3]), reverse=auto_reverse and not unified, free_goals=free_goals)
    collision = collision_monitor_parameters(collision_files)
    stop = collision['WheelchairStop']
    positions_x = stop['points'][::2]
    print(f"Collision Monitor STOP: x={min(positions_x):g} hingga {max(positions_x):g} m "
          f"dari poros, {stop['max_points'] + 1} titik. "
          f"APPROACH {collision['WheelchairApproach']['time_before_collision']:g} s, "
          f"batas umur scan {collision['source_timeout']:g} s.")
    if auto_reverse and not unified:
        print('AUTO reverse aktif hanya dengan --gerak: REEDS_SHEPP, batas 0.14 m/s, kurva reverse terukur.')
    if any(path.name == 'auto_reverse_open.yaml' for path in collision_files):
        print('Goal bebas AUTO: replan 1 Hz, bobot garis lebih rendah, dan inflasi global 0.70 m.')
    if unified:
        print('Tujuan web: jalur bebas dengan pemulihan mundur, serta akses SGLC yang diaudit.')
        print('DWB tujuan biasa 0–0.410471 m/s. Laju tanjakan mengikuti profil SGLC.')
    if auto_reverse and (free_goals or unified):
        tree = nav_share / 'config/navigation_auto_reverse.xml'
        if find_spec('ev_autonomy.reverse_recovery') is None or not tree.is_file():
            raise ValueError('Build ev_autonomy belum memasang guard dan behavior tree pemulihan mundur')
        print('Pemulihan AUTO: mundur pendek jika ruang belakang terverifikasi, lalu hitung ulang rute.')

    if active_controllers():
        raise ValueError('Sesi pengirim CAN lain masih berjalan')
    state = read_interface('can0')
    if 'UP' in state['flags']:
        check_up(state)
        counters = state['linkinfo']['info_data'].get('berr_counter')
        print(f'CAN UP 250000. Counter kernel: {counters}. Readback netral belum diuji.')
    else:
        info = state['linkinfo']['info_data']
        counters = info.get('berr_counter', {})
        if info.get('state') != 'STOPPED' or any(counters.get(key, 0) != 0 for key in ('tx', 'rx')):
            raise ValueError('CAN DOWN dengan error tersisa')
        print('CAN DOWN. Launcher dapat menyiapkannya saat uji gerak.')
except (CalledProcessError, OSError, KeyError, TypeError, ValueError, RuntimeError, yaml.YAMLError) as exc:
    raise SystemExit(f'Pemeriksaan gerak gagal: {exc}') from exc
PY
    fi
    printf 'Pemeriksaan awal selesai. Lokalisasi, Nav2 dan respons perangkat perlu diuji saat sesi aktif.\n'
    exit 0
fi

log_dir="$PWD/firmware/diagnosis_logs"
mkdir -p -- "$log_dir"
run_dir=$(mktemp -d "${XDG_RUNTIME_DIR:-/tmp}/ev-navigation.XXXXXX")
log_file=$(mktemp "$log_dir/uji_lokalisasi_$(date +%Y%m%d_%H%M%S)_XXXXXX.log")
exec {terminal_stdout}>&1 {terminal_stderr}>&2
exec > >(tee -i -- "$log_file") 2>&1
log_pid=$!
finish_session() {
    local status=$?
    local log_cleanup=(--hapus)
    if [[ "$compress_recording" == true && ( "$sglc_goal" == true || -n "$sglc_test_route" ) ]]; then
        # Keep DWB critic details even when their logger publishes only to the console.
        log_cleanup=()
    fi
    exec 1>&"$terminal_stdout" 2>&"$terminal_stderr"
    exec {terminal_stdout}>&- {terminal_stderr}>&-
    if wait "$log_pid" &&
        python3 scripts/analisis_bersihkan_otonom.py --log "$log_file" "${log_cleanup[@]}"; then
        rm -r -- "$run_dir"
        if (( ${#log_cleanup[@]} == 0 )); then
            printf 'Log diagnosis SGLC tersimpan: %s\n' "$log_file"
        fi
    else
        printf 'Log uji perlu diperiksa: %s dan %s\n' "$log_file" "$run_dir" >&2
    fi
    return "$status"
}
trap finish_session EXIT
printf 'Log uji: %s\n' "$log_file"
printf 'Peta statis Nav2 saat sesi mulai: %s\n' "$map_dir/map.yaml"
launch_args=("map_directory:=$map_dir" with_lidar:=true "localization:=$localization" "controller:=$controller"
             "reverse_preview:=$reverse_preview" "sglc_preview:=$sglc_preview"
             "auto_reverse:=$auto_reverse"
             "approach_preview:=$approach_preview" "lingkar_teknik_reverse:=$loop_reverse"
             "sglc_goal:=$sglc_goal" "sglc_auto_lorong:=$auto_sglc_lorong"
             "sglc_confirm_indoor:=$sglc_confirm_indoor")
if [[ "$approach_preview" == true ]]; then
    echo 'Pratinjau APPROACH aktif. Perintah Nav2 hanya dapat keluar ke topik pratinjau.'
fi
if [[ "$glim_enabled" == true ]]; then
    glim_gpu_args=()
    glim_prefix=$(ros2 pkg prefix glim 2>/dev/null || true)
    if [[ -n "$glim_prefix" && -s "$glim_prefix/lib/libodometry_estimation_gpu.so" ]]; then
        glim_gpu_args+=(--gpu)
        echo 'GLIM: plugin CUDA ditemukan, odometri lokal memakai GPU.'
    else
        echo 'GLIM: plugin CUDA tidak ditemukan, odometri lokal memakai CPU.'
    fi
    python3 scripts/replay_mid360_glim.py --odometry-profile "$run_dir/profile" "${glim_gpu_args[@]}"
    launch_args+=("glim_odom_profile:=$run_dir/profile/config")
    if [[ "$drive_requested" == true ]]; then
        echo 'AUTO fisik: odometri lokal GLIM, koreksi peta NDT dan penghindaran APPROACH.'
    else
        echo 'Pratinjau GLIM: odometri lokal GLIM dan koreksi peta NDT. CAN nonaktif.'
    fi
fi
if [[ -n "$sglc_test_route" ]]; then
    launch_args+=("sglc_test_route:=$sglc_test_route")
fi
if [[ "$narrow_passages" == true ]]; then
    launch_args+=(narrow_passages:=true)
    echo 'Profil celah aktif. Nav2 memakai laju rendah untuk rute pada peta.'
fi
if [[ "$narrow_preview" == true ]]; then
    launch_args+=(narrow_preview:=true)
    echo 'Pratinjau celah: inflasi global 0,15 m, lokal 0,05 m, STOP lebar 0,69 m dan APPROACH aktif. CAN nonaktif.'
fi
if [[ "$sglc_preview" == true ]]; then
    printf 'Pratinjau SGLC: arah maju dan mundur dipilih dari posisi dan orientasi tujuan RViz.\n'
fi
if [[ "$localization" == gps ]]; then
    printf '%s\n' 'Pose utama GPS. Nav2 menunggu fix GPS, odometri ENU dan LiDAR untuk halangan.'
    launch_args+=("gps_antenna_offset_xy:=${GPS_ANTENNA_OFFSET_XY:-[]}")
else
    if [[ "$sglc_goal" == true && "$auto_reverse" == true ]]; then
        printf '%s\n' 'Tunggu pengenalan lokasi parkir lewat LiDAR. Untuk posisi baru, atur 2D Pose Estimate di RViz.'
    else
        printf '%s\n' 'Atur 2D Pose Estimate di RViz. Nav2 menunggu pose LiDAR tervalidasi.'
    fi
fi
if [[ "$loop_requested" == true ]]; then
    launch_args+=(lingkar_teknik_loop:=true)
fi
if [[ -n "$recorded_route" ]]; then
    launch_args+=("recorded_route_file:=$recorded_route" "recorded_route_id:=$recorded_id")
fi
if [[ -n "$floor_reference" ]]; then
    launch_args+=("recorded_floor_map:=$floor_reference")
fi
if [[ -n "$alignment" ]]; then
    launch_args+=("gps_alignment:=$alignment")
fi
if [[ -n "$gps_port" ]]; then
    launch_args+=("gps_port:=$gps_port")
fi
if [[ -n "$drive_config" ]]; then
    launch_args+=("drive_calibration:=$drive_config")
    if [[ "$compress_recording" == true ]]; then
        launch_args+=("autonomy_recorder:=$PWD/scripts/record_sensor_trial.py"
                      autonomy_recorder_storage_preset:=zstd_fast)
    else
        echo 'Uji standar: ringkasan log setelah sesi. Tambahkan --rekam-kompres bila perlu MCAP.'
    fi
fi

# The map launcher sets the Jetson RViz renderer on the RViz process only.
ROS_LOG_DIR="$run_dir/ros_log" ros2 launch ev_autonomy dteti_navigation.launch.py "${launch_args[@]}"
