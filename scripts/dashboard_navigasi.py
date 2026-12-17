"""Serve the Lingkar Teknik dashboard and audited SGLC goal selection."""
import hashlib
import json
import math
import os
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Event, Lock, Thread
from time import monotonic
from urllib.parse import urlsplit
from uuid import uuid4
import sys

import numpy as np
from numpy.lib.recfunctions import structured_to_unstructured
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener, TransformException

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / 'web/navigasi'
CONFIG = ROOT / 'src/ev_autonomy/config'
sys.path.insert(0, str(CONFIG.parent))
from ev_autonomy.campus_destinations import load_destinations
from charger_locations import ChargerLocations
MAP_HASH = 'ef3cbb5260e19d9b32dc243f4dd2a850ceb73cf30098f3e38455e736d32f34d2'
SGLC_MAP_HASH = 'd9f505ae097f44bbeb671c1750cdaf7b0aea71a7fefd72f1ade82d0ca4ef28c2'
# OccupancyGrid hash for maps/nav2_teknik_koreksi_20261215/map.pgm.
# The map server publishes the grid bottom-up, with 205-valued cells unknown.
LATEST_MAP_HASH = 'f47868caac6d4c7f20097cecbefa771fa343c4e5edaa7c5bdd0edb107967ed09'
LATEST_MAP_IMAGE_HASH = '404bb5c0cba45eab0e7adb0a5abd736e7c8f755361041360c93138a90603ae83'
GOAL_START_STATES = frozenset((
    'FREE', 'NAV_READY', 'NAV_PLANNING', 'NAV_NO_PATH', 'NAV_DONE',
    'REPLAY_DONE', 'REPLAY_APPROACH_NO_PATH', 'REPLAY_APPROACH_PLANNING',
    'SGLC_START_READY', 'SGLC_INDOOR_READY', 'SGLC_WAITING_ROUTE',
))


def inside_corridor(x, y, corridor):
    first, last = corridor[:-1, :2], corridor[1:, :2]
    vectors = last - first
    offsets = np.asarray([x, y]) - first
    squared = np.sum(vectors * vectors, axis=1)
    fraction = np.divide(np.sum(offsets * vectors, axis=1), squared,
                         out=np.zeros_like(squared), where=squared > 0)
    distance = np.linalg.norm(offsets - np.clip(fraction, 0, 1)[:, None] * vectors, axis=1)
    return bool(np.min(distance) <= .20)


def compass_map_yaw(raw_deg, sign, offset_deg, rotation):
    bearing = math.radians(sign * raw_deg + offset_deg)
    x, y = np.asarray([math.sin(bearing), math.cos(bearing)]) @ rotation
    return math.atan2(y, x)


class Dashboard(Node):
    def __init__(self):
        super().__init__('dashboard_navigasi')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.map_state = 'Menunggu peta ROS'
        self.tracking = ''
        self.scan = None
        self.pose = None
        self.map_hash = None
        self.seed_grid = None
        self.seed_pending = False
        self.seed_sent_at = -math.inf
        self.compass = None
        self.compass_calibration = None
        try:
            sign = int(os.environ['EV_COMPASS_SIGN'])
            offset = float(os.environ['EV_COMPASS_TRUE_NORTH_OFFSET_DEG'])
            if sign not in (-1, 1) or not math.isfinite(offset):
                raise ValueError('Arah kompas harus +1 atau -1 dan offset harus terbatas.')
            registration = json.loads((WEB / 'data/referensi-map.json').read_text())
            self.compass_calibration = sign, offset, registration['rotation']
        except KeyError:
            pass
        except (ValueError, OSError) as exc:
            self.get_logger().warning(f'Kalibrasi heading tidak dimuat: {exc}')
        self.mode = self.start_status = self.phase = ''
        self.mode_time = -math.inf
        self.path = (0, [])
        self.nav_goal = None
        self.goal_lock = Lock()
        self.charger_lock = Lock()
        self.charger_search_lock = Lock()
        self.charger_planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.charger_store = None
        self.charger_data = None
        self.charger_revision = uuid4().hex
        try:
            self.charger_store = ChargerLocations(ROOT / 'config/charger-teknik.json',
                                                   ROOT / 'maps/nav2_teknik_koreksi_20261215',
                                                   LATEST_MAP_IMAGE_HASH)
            self.charger_data = self.charger_store.load()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'Titik charger tidak dimuat: {exc}')
        self.departments = {}
        try:
            entries = load_destinations(WEB / 'data/campus-destinations.json',
                                        ROOT / 'maps/nav2_teknik_koreksi_20261215',
                                        ROOT / 'config/tujuan-departemen-teknik.json')
            self.departments = {key: {'id': key, 'label': item['label'], 'goal': item.get('goal')}
                                for key, item in entries.items()}
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'Tujuan departemen tidak dimuat: {exc}')
        self.targets = json.loads((CONFIG / 'sglc_ramp_targets.json').read_text())['ramps']
        routes = json.loads((CONFIG / 'rute_uji_sglc_naik.json').read_text())['routes']
        self.p3 = routes['naik-dteti']['poses'][-1]
        self.corridor = np.asarray(routes['dalam']['poses'])
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.corridor[:, :2], axis=0), axis=1))]
        self.indoor = [float(np.interp(2., distance, column)) for column in self.corridor.T]
        self.last_cloud = -math.inf
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_update, qos)
        self.create_subscription(String, '/navigation/localization_status', self.status, qos)
        self.create_subscription(String, '/control/mode', self.mode_update, 1)
        self.create_subscription(Float32, '/compass/heading_raw_deg', self.compass_update, 1)
        self.create_subscription(String, '/navigation/start_status', self.start_update, qos)
        self.create_subscription(String, '/navigation/sglc_phase', self.phase_update, 1)
        self.create_subscription(NavPath, '/navigation/preview_path', self.path_update, qos)
        self.create_subscription(PoseStamped, '/dteti/selected_goal', self.goal_update, qos)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.web_goal_pub = self.create_publisher(PoseStamped, '/navigation/web_goal', 1)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.create_subscription(PointCloud2, '/navigation/lidar_returns', self.cloud, qos_profile_sensor_data)
        self.create_timer(.2, self.locate)

    def map_update(self, msg):
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        legacy_geometry = ((info.width, info.height) == (1065, 1356) and
                           np.allclose([info.resolution, p.x, p.y, q.x, q.y, q.z, abs(q.w)],
                                       [.2, -60.4, -183, 0, 0, 0, 1], rtol=0, atol=1e-4))
        latest_geometry = ((info.width, info.height) == (2621, 3076) and
                           np.allclose([info.resolution, p.x, p.y, q.x, q.y, q.z, abs(q.w)],
                                       [.2, -200, -389, 0, 0, 0, 1], rtol=0, atol=1e-4))
        matches = msg.header.frame_id == 'map' and (legacy_geometry or latest_geometry)
        self.map_hash = hashlib.sha256(bytes(memoryview(msg.data))).hexdigest() if matches else None
        self.seed_grid = msg if self.map_hash == LATEST_MAP_HASH else None
        self.map_state = 'Peta v2 cocok' if self.map_hash in (MAP_HASH, SGLC_MAP_HASH, LATEST_MAP_HASH) else 'Peta ROS berbeda'

    def status(self, msg):
        with self.goal_lock:
            self.tracking = msg.data
            if msg.data in ('TRACKING', 'SEED_MISMATCH', 'NO_MATCH', 'LOST'):
                self.seed_pending = False

    def compass_update(self, msg):
        self.compass = (monotonic(), msg.data) if 0. <= msg.data < 360. else None

    def compass_snapshot(self):
        sample = self.compass
        if (sample is None or monotonic() - sample[0] > 2.
                or self.count_publishers('/compass/heading_raw_deg') != 1):
            return None, None
        raw = sample[1]
        yaw = (compass_map_yaw(raw, *self.compass_calibration)
               if self.compass_calibration is not None and self.map_hash == LATEST_MAP_HASH else None)
        return raw, yaw

    def initial_pose_ready(self, mode):
        return (mode == 'MANUAL' and self.seed_grid is not None
                and self.count_publishers('/map') == 1
                and self.count_publishers('/control/mode') == 1
                and self.count_publishers('/navigation/localization_status') == 1
                and self.initial_pose_pub.get_subscription_count() > 0)

    def free_map_point(self, x, y):
        grid = self.seed_grid
        if grid is None:
            return False
        info = grid.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        return (0 <= col < info.width and 0 <= row < info.height
                and grid.data[row * info.width + col] == 0)

    def nearest_free_map_point(self, x, y, max_radius_m=1.0):
        """Return the centre of the closest known-free map cell.

        A click near a cell edge (or on a one-cell speck of unknown space) is
        common on the web map.  Snapping only to a known-free cell keeps the
        map safety rule intact while removing that avoidable precision
        requirement from the initial-pose picker.
        """
        grid = self.seed_grid
        if grid is None:
            return None
        info = grid.info
        resolution = float(info.resolution)
        if not math.isfinite(resolution) or resolution <= 0:
            return None
        col0 = math.floor((x - info.origin.position.x) / resolution)
        row0 = math.floor((y - info.origin.position.y) / resolution)
        radius = max(0, int(math.ceil(max_radius_m / resolution)))
        best = None
        for row in range(row0 - radius, row0 + radius + 1):
            if row < 0 or row >= info.height:
                continue
            for col in range(col0 - radius, col0 + radius + 1):
                if col < 0 or col >= info.width:
                    continue
                if grid.data[row * info.width + col] != 0:
                    continue
                cx = info.origin.position.x + (col + .5) * resolution
                cy = info.origin.position.y + (row + .5) * resolution
                distance = math.hypot(cx - x, cy - y)
                if distance <= max_radius_m + 1e-9 and (best is None or distance < best[0]):
                    best = (distance, cx, cy)
        return None if best is None else best

    def submit_initial_pose(self, data):
        values = [data.get(key) for key in ('x', 'y', 'yaw')] if isinstance(data, dict) else []
        if (len(values) != 3 or not all(type(v) in (int, float) and -10000 <= v <= 10000
                                        for v in values) or not -math.pi <= values[2] <= math.pi):
            return 422, {'message': 'Pilih posisi dan arah di peta.'}
        if data.get('map_sha256') != LATEST_MAP_IMAGE_HASH:
            return 409, {'message': 'Versi peta berbeda. Muat ulang dashboard.'}
        x, y, yaw = values
        with self.goal_lock:
            if not self.snapshot()['initial_pose_ready']:
                return 409, {'message': 'Siapkan navigasi dan pilih mode MANUAL.'}
            snapped = self.nearest_free_map_point(x, y)
            if snapped is None:
                return 422, {'message': 'Pilih titik kursi di area putih (maksimal 1 m dari lantai yang dipetakan).'}
            snap_distance, x, y = snapped
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = .25
            msg.pose.covariance[35] = math.radians(15) ** 2
            self.seed_pending = True
            self.seed_sent_at = monotonic()
            self.pose = None
            self.tracking = ''
            self.initial_pose_pub.publish(msg)
            message = 'Posisi dikirim. Tunggu LiDAR.'
            if snap_distance > .03:
                message = f'Posisi disesuaikan {snap_distance:.1f} m ke sel lantai terdekat. Tunggu LiDAR.'
            return 202, {'message': message, 'snapped': snap_distance > .03,
                         'position': [x, y]}

    def mode_update(self, msg):
        self.mode, self.mode_time = msg.data, monotonic()

    def start_update(self, msg):
        self.start_status = msg.data

    def phase_update(self, msg):
        self.phase = msg.data

    def path_update(self, msg):
        points = [[pose.pose.position.x, pose.pose.position.y] for pose in msg.poses]
        valid = msg.header.frame_id == 'map' and all(math.isfinite(v) for point in points for v in point)
        self.path = (self.path[0] + 1, points if valid else [])

    def goal_update(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.nav_goal = (
            [p.x, p.y, math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))]
            if msg.header.frame_id == 'map' and all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w)))
            else None)

    def manual_ready(self, pose, mode):
        return (bool(pose) and self.map_hash == SGLC_MAP_HASH and mode == 'MANUAL'
                and self.count_publishers('/navigation/sglc_door') == 1
                and self.count_subscribers('/goal_pose') >= 1)

    def get_chargers(self):
        with self.charger_lock:
            if self.charger_data is None:
                return 503, {'message': 'Data charger atau peta tidak dapat dimuat.'}
            return 200, {**self.charger_data, 'revision': self.charger_revision}

    def save_chargers(self, data):
        with self.charger_lock:
            if self.charger_data is None:
                return 503, {'message': 'Data charger atau peta tidak dapat dimuat.'}
            if not isinstance(data, dict) or not isinstance(data.get('revision'), str):
                return 400, {'message': 'Format data charger tidak valid.'}
            if data['revision'] != self.charger_revision:
                return 409, {'message': 'Data charger berubah. Muat ulang editor.'}
            try:
                self.charger_data = self.charger_store.save(data)
            except ValueError as exc:
                return 422, {'message': str(exc)}
            except OSError as exc:
                self.get_logger().warning(f'Titik charger gagal disimpan: {exc}')
                return 500, {'message': 'Jetson gagal menyimpan data charger.'}
            self.charger_revision = uuid4().hex
            return 200, {**self.charger_data, 'revision': self.charger_revision}

    def nearest_charger(self, _request):
        if not self.charger_search_lock.acquire(blocking=False):
            return 409, {'message': 'Pencarian charger sedang berjalan.'}
        try:
            initial = self.snapshot()
            if not initial['goal_ready']:
                return 409, {'message': initial['goal_wait']}
            status, data = self.get_chargers()
            if status != 200:
                return status, data
            if not data['chargers']:
                return 404, {'message': 'Belum ada titik charger di peta.'}
            if not self.charger_planner.server_is_ready():
                return 503, {'message': 'Planner Nav2 belum siap.'}
            start = self.goal_pose(*initial['pose'])
            deadline = monotonic() + 35.
            best = None

            def wait(future):
                completed = Event()
                future.add_done_callback(lambda _: completed.set())
                if not completed.wait(max(0., deadline - monotonic())):
                    raise TimeoutError
                return future.result()

            for point in data['chargers']:
                x, y, yaw = point['goal']
                if not self.free_map_point(x, y):
                    continue
                request = ComputePathToPose.Goal(
                    start=start, use_start=True, goal=self.goal_pose(x, y, yaw), planner_id='GridBased')
                accepted = self.charger_planner.send_goal_async(request)
                try:
                    handle = wait(accepted)
                except TimeoutError:
                    def cancel_if_accepted(future):
                        handle = future.result()
                        if handle.accepted:
                            handle.cancel_goal_async()
                    accepted.add_done_callback(cancel_if_accepted)
                    raise
                if not handle.accepted:
                    return 503, {'message': 'Planner Nav2 menolak permintaan. Coba lagi.'}
                try:
                    result = wait(handle.get_result_async())
                except TimeoutError:
                    handle.cancel_goal_async()
                    raise
                if result.status != GoalStatus.STATUS_SUCCEEDED:
                    continue
                path = [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]
                if (not path or not all(math.isfinite(v) for xy in path for v in xy)
                        or math.dist(path[-1], (x, y)) > .31):
                    continue
                length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                if best is None or length < best['distance_m']:
                    best = {'charger': point, 'path': path, 'distance_m': length}

            live = self.snapshot()
            if not live['goal_ready']:
                return 409, {'message': live['goal_wait']}
            if (data['revision'] != self.charger_revision
                    or math.dist(live['pose'][:2], initial['pose'][:2]) > .3
                    or abs(math.remainder(live['pose'][2] - initial['pose'][2], math.tau)) > .25):
                return 409, {'message': 'Posisi atau daftar charger berubah. Cari ulang.'}
            if best is None:
                return 422, {'message': 'Nav2 belum menemukan jalur ke titik charger.'}
            return 200, best
        except TimeoutError:
            return 504, {'message': 'Nav2 belum selesai membandingkan jalur charger. Coba lagi.'}
        finally:
            self.charger_search_lock.release()

    def submit_web_goal(self, goal):
        if not isinstance(goal, dict):
            return 422, {'message': 'Pilih tujuan pada peta.'}
        if goal.get('destination') == 'sglc':
            x, y, yaw = self.indoor
        elif goal.get('destination') == 'department':
            entry = self.departments.get(goal['id']) if isinstance(goal.get('id'), str) else None
            if entry is None or entry['goal'] is None or entry['id'] == 'sglc':
                return 422, {'message': 'Tentukan dan validasi titik berhenti departemen terlebih dahulu.'}
            x, y, yaw = entry['goal']
            if inside_corridor(x, y, self.corridor) or math.hypot(x-self.p3[0], y-self.p3[1]) <= .50:
                return 422, {'message': 'Titik departemen tumpang tindih dengan lintasan SGLC.'}
        elif goal.get('destination') == 'charger':
            with self.charger_lock:
                points = self.charger_data['chargers'] if self.charger_data else []
                entry = next((p for p in points if p['id'] == goal.get('id')), None)
            if entry is None:
                return 422, {'message': 'Titik charger sudah berubah. Pilih ulang dari peta.'}
            x, y, yaw = entry['goal']
        elif goal.get('destination') in ('map', 'indoor'):
            values = [goal.get(key) for key in ('x', 'y', 'yaw_deg')]
            if not all(type(v) in (int, float) and -10000 <= v <= 10000 for v in values):
                return 422, {'message': 'Koordinat tujuan tidak valid.'}
            x, y, yaw_deg = values
            if not -180 <= yaw_deg <= 180:
                return 422, {'message': 'Arah tujuan harus antara −180° dan 180°.'}
            if 'map_sha256' in goal and goal['map_sha256'] != LATEST_MAP_IMAGE_HASH:
                return 409, {'message': 'Versi peta berbeda. Muat ulang dashboard.'}
            if goal['destination'] == 'indoor' and not inside_corridor(x, y, self.corridor):
                return 422, {'message': 'Pilih titik pada jalur lorong yang ditampilkan.'}
            yaw = math.radians(yaw_deg)
        else:
            return 422, {'message': 'Pilih SGLC atau titik pada peta Nav2.'}
        with self.goal_lock:
            live = self.snapshot()
            if not live['goal_ready']:
                return 409, {'message': live['goal_wait']}
            if ('map_sha256' in goal or goal.get('destination') == 'charger') and not self.free_map_point(x, y):
                return 422, {'message': 'Tandai tujuan pada lantai yang dipetakan bebas.'}
            return self.publish_goal(self.web_goal_pub, live, x, y, yaw)

    def submit_goal(self, goal):
        if not isinstance(goal, dict) or goal.get('ramp') != 'C1':
            return 422, {'message': 'Goal fisik tersedia untuk rute C1.'}
        values = [goal.get(key) for key in ('x', 'y', 'yaw_deg')]
        if not all(type(v) in (int, float) and -10000 <= v <= 10000 for v in values):
            return 422, {'message': 'Isi X, Y, dan arah dalam angka.'}
        x, y, yaw_deg = values
        if not -180 <= yaw_deg <= 180:
            return 422, {'message': 'Arah harus antara −180° dan 180°.'}
        yaw = math.radians(yaw_deg)
        px, py, heading = self.p3
        at_p3 = math.hypot(x - px, y - py) <= .45
        if at_p3 and abs(math.remainder(yaw - heading, 2*math.pi)) > .20:
            return 422, {'message': 'Samakan arah P3 dengan arah rute tersimpan.'}
        if not at_p3 and not inside_corridor(x, y, self.corridor):
            return 422, {'message': 'Pilih P3 atau titik pada garis lorong C1 yang diaudit.'}
        with self.goal_lock:
            live = self.snapshot()
            if not live['manual_ready']:
                return 409, {'message': 'Tunggu peta dan lokalisasi SGLC siap dengan gamepad dalam mode MANUAL.'}
            publisher = self.web_goal_pub if live['goal_ready'] else self.goal_pub
            return self.publish_goal(publisher, live, x, y, yaw)

    def goal_pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return msg

    def publish_goal(self, publisher, live, x, y, yaw):
        publisher.publish(self.goal_pose(x, y, yaw))
        return 202, dict(message='Tujuan dikirim. Menunggu rute Nav2.', path_seq=live['path_seq'],
                         goal=[x, y, math.degrees(yaw)])

    def fresh(self, stamp):
        return -.05 <= (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9 <= .7

    def locate(self):
        self.pose = None
        if self.tracking != 'TRACKING' or self.map_state != 'Peta v2 cocok':
            return
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        if self.fresh(tf.header.stamp):
            p, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.pose = monotonic(), [p.x,p.y,yaw]

    def cloud(self, msg):
        if monotonic()-self.last_cloud < .15:
            return
        self.last_cloud = monotonic()
        self.scan = None
        if not self.fresh(msg.header.stamp):
            return
        try:
            tf = self.tf.lookup_transform('base_link',msg.header.frame_id,Time.from_msg(msg.header.stamp)).transform
            points = read_points(msg, field_names=['x','y','z'], skip_nans=True)
            xyz = structured_to_unstructured(points).reshape(-1,3)
            q,t = tf.rotation,tf.translation
            xyz = Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(xyz) + [t.x,t.y,t.z]
        except (TransformException, ValueError):
            return
        x,y,z = xyz.T
        inside = (x>=-.26)&(x<=.875)&(abs(y)<=.33)
        keep = (~inside)&(z>=.14)&(z<=1.9)&(np.hypot(x,y)<=4)
        cells = np.unique(np.floor(xyz[keep,:2]/.1).astype(int),axis=0)
        self.scan = monotonic(), ((cells+.5)*.1).round(2).tolist()

    def snapshot(self):
        def recent(entry):
            return entry[1] if entry and monotonic()-entry[0]<.8 else None
        localization_online = self.count_publishers('/navigation/localization_status') == 1
        tracking = self.tracking if localization_online else ''
        pose = recent(self.pose) if not self.seed_pending and tracking == 'TRACKING' and self.map_state == 'Peta v2 cocok' else None
        scan = recent(self.scan)
        mode = self.mode if monotonic() - self.mode_time < .8 else ''
        sequence, path = self.path
        if self.count_publishers('/navigation/preview_path') != 1:
            path = []
        unified = any(endpoint.node_name == 'navigation_goal'
                      for endpoint in self.get_subscriptions_info_by_topic('/navigation/web_goal'))
        nav_status = self.start_status if self.count_publishers('/navigation/start_status') == 1 else ''
        if not unified:
            goal_wait = 'Siapkan navigasi di Jetson.'
        elif mode != 'MANUAL' or self.count_publishers('/control/mode') != 1:
            goal_wait = 'Pilih mode MANUAL di gamepad.'
        elif self.map_hash != LATEST_MAP_HASH or self.count_publishers('/map') != 1:
            goal_wait = 'Menunggu peta Nav2 yang sesuai.'
        elif not pose:
            goal_wait = ('Posisi awal belum diterima. Coba tandai posisi dan arah lagi.'
                         if self.seed_pending and monotonic() - self.seed_sent_at > 6.
                         else 'Tunggu pose LiDAR tervalidasi atau atur Titik awal.')
        elif scan is None:
            goal_wait = 'Menunggu scan LiDAR segar.'
        elif nav_status not in GOAL_START_STATES:
            if nav_status.startswith(('MANUAL_V2_UNKNOWN', 'MANUAL_V2_OCCUPIED', 'MANUAL_V2_FREE_COSTMAP_', 'BLOCKED', 'OUTSIDE_MAP', 'UNKNOWN')):
                goal_wait = f'Posisi awal belum bebas di costmap ({nav_status}).'
            else:
                goal_wait = f'Menunggu Nav2 siap ({nav_status or "costmap"}).'
        else:
            goal_wait = ''
        goal_ready = not goal_wait
        raw_heading, map_yaw = self.compass_snapshot()
        return dict(pose=pose, points=scan, map_status=self.map_state, localization=tracking,
                    compass_raw_deg=raw_heading, compass_map_yaw=map_yaw,
                    control_mode=mode, start_status=nav_status if pose else '', goal_wait=goal_wait,
                    sglc_phase=self.phase if pose else '', goal_ready=goal_ready, unified=unified,
                    initial_pose_ready=self.initial_pose_ready(mode),
                    manual_ready=goal_ready or self.manual_ready(pose, mode),
                    path_seq=sequence,
                    nav_goal=self.nav_goal if pose and path else None,
                    nav_path=path if pose and self.map_hash in (SGLC_MAP_HASH, LATEST_MAP_HASH) else [])


class Handler(SimpleHTTPRequestHandler):
    def do_GET(self):
        node = self.server.node
        if self.path == '/api/live':
            return self.json_response(200, node.snapshot())
        if self.path == '/api/manual-targets':
            return self.json_response(200, dict(ramps=node.targets, p3=node.p3, indoor=node.indoor))
        if self.path == '/api/departments':
            return self.json_response(200, list(node.departments.values()))
        if self.path == '/api/chargers':
            return self.json_response(*node.get_chargers())
        return super().do_GET()

    def do_POST(self):
        if self.path not in ('/api/manual-goal', '/api/goal', '/api/initial-pose',
                             '/api/chargers', '/api/nearest-charger'):
            return self.send_error(404)
        origin = self.headers.get('Origin', '')
        host = self.headers.get('Host', '')
        try:
            host_name = urlsplit(origin).hostname
        except ValueError:
            host_name = None
        if (origin != f'http://{host}' or host_name not in ('127.0.0.1', 'localhost')
                or self.headers.get_content_type() != 'application/json'):
            return self.json_response(403, {'message': 'Buka dashboard lokal untuk memilih goal.'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            limit = 16384 if self.path == '/api/chargers' else 512
            if not 0 < length <= limit:
                raise ValueError('Invalid content length')
            goal = json.loads(self.rfile.read(length))
        except ValueError:
            return self.json_response(400, {'message': 'Format goal tidak valid.'})
        node = self.server.node
        submit = {'/api/goal': node.submit_web_goal, '/api/manual-goal': node.submit_goal,
                  '/api/initial-pose': node.submit_initial_pose, '/api/chargers': node.save_chargers,
                  '/api/nearest-charger': node.nearest_charger}[self.path]
        status, payload = submit(goal)
        return self.json_response(status, payload)

    def json_response(self, status, data):
        body = json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type','application/json')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    rclpy.init()
    node = Dashboard()
    server = ThreadingHTTPServer(('127.0.0.1',8765),partial(Handler,directory=WEB))
    server.node = node
    Thread(target=server.serve_forever,daemon=True).start()
    print('Dashboard http://127.0.0.1:8765',flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
