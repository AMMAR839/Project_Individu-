"""Plan for RViz goals and gate Nav2 velocity behind the existing selector."""

from copy import deepcopy
from hashlib import sha256
import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from builtin_interfaces.msg import Duration
from nav2_msgs.action import (
    ComputePathThroughPoses, ComputePathToPose, FollowPath, NavigateThroughPoses, NavigateToPose,
    Spin,
)
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .goal_cells import costmap_cell, nearby_goal
from .navigation_pose import LIDAR_UPDATE_WAIT_S, LIDAR_WAIT_STATUS
from .recorded_route import (
    SGLC_INDOOR_TARGET_DISTANCE_M, footprint_is_free, near_route, next_loop_goal,
    path_to_clicked_position, ramp_entry_path, ramp_flat_entries, ramp_lateral_path, ramp_planner_entries, recorded_occupancy, select_route_suffix, swept_path_is_free,
    trim_poses_at_distance, wrapped,
)


MAX_GOAL_SNAP_RADIUS_M = 0.30
SGLC_GOAL_RADIUS_M = 0.50
SGLC_GOAL_HEADING_RAD = 0.22
# A click anywhere on the mapped indoor centreline must still use the ramp.
SGLC_INDOOR_GOAL_TOLERANCE_M = 0.75
POSE_PAUSE_S = .25
CHECKED_VELOCITY_MAX_AGE_S = .18
# Humble's Wait recovery does not stream velocity commands. Allow the
# eight-second wait plus two seconds for Nav2 to resume or enter BackUp.
REVERSE_RECOVERY_NEUTRAL_S = 10.

# Manual V2 contains a measured U-turn immediately after the P3 landing.  A
# wheelchair footprint cannot safely drive that point-robot arc at the DWB
# forward-turn limit.  The landing below is a free, surveyed place to pivot;
# the check in ``split_sglc_hairpin`` makes this correction map/footprint
# dependent and falls back to the original audited path if it is not valid.
SGLC_HAIRPIN_MARKER = np.array([35.23, -44.99])
# The DWB landing controller consistently settles at this open part of the
# mapped landing.  It is the nearest footprint-safe spin centre, so the
# explicit Spin does not ask the chair to rotate inside the narrow hairpin.
SGLC_HAIRPIN_PIVOT = np.array([35.62, -44.69])
SGLC_HAIRPIN_HEADING = -1.53


def checked_curve(values):
    """Validate measured pairs of SI speed and normalized demand."""
    samples = np.asarray(values, dtype=float)
    if samples.ndim != 2 or samples.shape[1] != 2 or len(samples) < 2:
        raise ValueError('Provide at least two measured (speed, demand) pairs per direction')
    if (not np.isfinite(samples).all() or np.any(samples <= 0.)
            or np.any(np.diff(samples, axis=0) <= 0.) or samples[-1, 1] > .5):
        raise ValueError('Measured speeds and demands must strictly increase')
    return samples


def checked_drive_curves(calibration, *, allow_reverse):
    """Load the drive curves, accepting older files without spin curves."""
    names = ('forward', 'left', 'right', 'reverse') if allow_reverse else ('forward', 'left', 'right')
    curves = {name: checked_curve(calibration[name]) for name in names}
    for direction in ('left', 'right'):
        name = f'spin_{direction}'
        try:
            curves[name] = checked_curve(calibration.get(name, curves[direction]))
        except (TypeError, ValueError) as error:
            raise ValueError(f'{name}: {error}') from error
    return curves


def count_reverse_segments(path):
    count = 0
    for start, end in zip(path.poses, path.poses[1:]):
        a, b = start.pose, end.pose
        q = a.orientation
        hx, hy = 1. - 2. * (q.y*q.y + q.z*q.z), 2. * (q.w*q.z + q.x*q.y)
        count += (b.position.x-a.position.x)*hx + (b.position.y-a.position.y)*hy < -1e-3
    return count


def split_sglc_hairpin(route, grid, geometry, bounds):
    """Return ``(prefix, suffix, spin_yaw)`` for the mapped SGLC hairpin.

    The correction is deliberately conservative: it only applies to the
    Manual V2 route containing the known landing marker and only when both
    straight chords and the in-place rotation are free for the current
    wheelchair footprint.  Other ramps/routes are left unchanged.
    """
    route = np.asarray(route, dtype=float)
    if (route.ndim != 2 or route.shape[1] != 3 or len(route) < 20
            or not np.isfinite(route).all() or grid is None):
        return route, None, None
    marker_index = int(np.argmin(np.linalg.norm(route[:, :2] - SGLC_HAIRPIN_MARKER, axis=1)))
    if float(np.linalg.norm(route[marker_index, :2] - SGLC_HAIRPIN_MARKER)) > .35:
        return route, None, None
    # Keep several measured poses before the turn and rejoin after its tight
    # portion.  The pivot is validated against the exact saved occupancy grid.
    start_index = max(0, marker_index - 21)
    end_index = min(len(route) - 1, marker_index + 3)
    # Approach the pivot with the heading of the last straight chord.  Using
    # the recorded pose yaw here makes DWB try to hold the old hairpin heading
    # at the pivot, which is outside its terminal yaw tolerance and causes a
    # false progress failure before the explicit Spin action can run.
    pivot_heading = math.atan2(
        SGLC_HAIRPIN_PIVOT[1] - route[start_index, 1],
        SGLC_HAIRPIN_PIVOT[0] - route[start_index, 0])
    pivot = np.array([SGLC_HAIRPIN_PIVOT[0], SGLC_HAIRPIN_PIVOT[1], pivot_heading])
    spun = pivot.copy()
    spun[2] = SGLC_HAIRPIN_HEADING
    prefix = np.vstack((route[:start_index + 1], pivot))
    suffix = np.vstack((spun, route[end_index:]))
    try:
        prefix_ok = swept_path_is_free(grid, geometry, bounds, prefix, spacing=.025)
        spin_ok = swept_path_is_free(grid, geometry, bounds,
                                     np.vstack((pivot, spun)), spacing=.01)
        suffix_ok = swept_path_is_free(grid, geometry, bounds, suffix, spacing=.025)
    except (TypeError, ValueError, IndexError):
        return route, None, None
    if not (prefix_ok and spin_ok and suffix_ok):
        return route, None, None
    return prefix, suffix, float(SGLC_HAIRPIN_HEADING)


class NavigationGoal(Node):
    def __init__(self):
        super().__init__('navigation_goal')
        self.drive = self.declare_parameter('drive', False).value
        self.gps_primary = self.declare_parameter('gps_primary', False).value
        self.require_lidar_tracking = self.declare_parameter('require_lidar_tracking', False).value
        self.localization_state = ('WAITING_FOR_GPS_LOCALIZATION' if self.gps_primary
                                   else 'WAITING_FOR_SEED')
        self.static_map_ok = False
        self.curves = {}
        self.forward_limit_mps = self.declare_parameter('forward_limit_mps', .25).value
        self.allow_auto_reverse = self.declare_parameter('allow_auto_reverse', False).value
        self.reverse_recovery = self.declare_parameter('reverse_recovery', False).value
        self.unified_goals = self.declare_parameter('unified_goals', False).value
        self.reverse_limit_mps = self.declare_parameter('reverse_limit_mps', .0).value
        self.configured_turn_limit_rad_s = self.declare_parameter('turn_limit_rad_s', .22).value
        self.add_on_set_parameters_callback(self.validate_turn_limit)
        self.goal_snap_radius = self.declare_parameter(
            'goal_snap_radius_m', MAX_GOAL_SNAP_RADIUS_M).value
        if not (math.isfinite(self.goal_snap_radius)
                and 0. <= self.goal_snap_radius <= MAX_GOAL_SNAP_RADIUS_M):
            raise ValueError(f'Goal snap radius must be between 0 and {MAX_GOAL_SNAP_RADIUS_M:.2f} m')
        if self.drive:
            directory = self.declare_parameter('static_map_directory', '').value
            if not directory:
                raise ValueError('Physical navigation requires the Manual V2 static map')
            static_grid, self.static_geometry, _ = recorded_occupancy(directory)
            self.static_hash = sha256(static_grid.tobytes()).hexdigest()
            if not isinstance(self.allow_auto_reverse, bool):
                raise ValueError('allow_auto_reverse must be boolean')
            if not (math.isfinite(self.forward_limit_mps) and self.forward_limit_mps > 0.
                    and math.isfinite(self.configured_turn_limit_rad_s)
                    and self.configured_turn_limit_rad_s > 0.):
                raise ValueError('Expected positive finite calibrated speed limits')
            if self.allow_auto_reverse and not (
                    math.isfinite(self.reverse_limit_mps) and self.reverse_limit_mps > 0.):
                raise ValueError('AUTO reverse requires a positive reverse_limit_mps')
            curve_names = ('forward', 'left', 'right', 'reverse') if self.allow_auto_reverse else (
                'forward', 'left', 'right')
            for name in curve_names:
                pairs = self.declare_parameter(name + '_calibration', [0.]).value
                self.curves[name] = checked_curve(np.reshape(pairs, (-1, 2)))
            for direction in ('left', 'right'):
                name = f'spin_{direction}'
                default = self.curves[direction].ravel().tolist()
                pairs = self.declare_parameter(name + '_calibration', default).value
                self.curves[name] = checked_curve(np.reshape(pairs, (-1, 2)))
            if self.allow_auto_reverse and self.reverse_limit_mps > self.curves['reverse'][-1, 0]:
                raise ValueError('reverse_limit_mps exceeds the measured reverse curve')
        entries = self.declare_parameter('preview_entries', [0.]).value
        self.preview_entries = [] if self.drive or len(entries) < 3 else np.asarray(entries).reshape(-1, 3)
        self.entries_tried = set()
        self.automatic_preview = False
        self.plan = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        recorded = np.asarray(self.declare_parameter('recorded_poses', [0.]).value)
        self.recorded = None if np.array_equal(recorded, [0.]) else recorded.reshape(-1, 3)
        self.recorded_auto_approach = self.declare_parameter('recorded_auto_approach', False).value
        self.ramp_entry = self.declare_parameter('ramp_entry', False).value
        self.ramp_retry_s = self.declare_parameter('ramp_retry_s', 1.0).value
        if not .5 <= self.ramp_retry_s <= 3.:
            raise ValueError('ramp_retry_s harus antara 0.5 dan 3 detik')
        alternate = np.asarray(self.declare_parameter('recorded_alternative_poses', [0.]).value)
        self.recorded_alternative = (None if np.array_equal(alternate, [0.])
                                     else alternate.reshape(-1, 3))
        candidates_text = self.declare_parameter('recorded_route_candidates_json', '').value
        self.sglc_ramp_candidates = []
        if candidates_text:
            try:
                raw_candidates = json.loads(candidates_text)
                self.sglc_ramp_candidates = [np.asarray(candidate, dtype=float)
                                             for candidate in raw_candidates]
            except (TypeError, ValueError, json.JSONDecodeError) as error:
                raise ValueError('Invalid audited SGLC ramp candidate JSON') from error
            if any(route.ndim != 2 or route.shape[1] != 3 or len(route) < 3
                   or not np.isfinite(route).all() for route in self.sglc_ramp_candidates):
                raise ValueError('SGLC ramp candidates must contain finite Nx3 paths')
        if not self.sglc_ramp_candidates:
            self.sglc_ramp_candidates = [route for route in (self.recorded,
                                                               self.recorded_alternative)
                                         if route is not None]
        self.recorded_route_auto_join = self.declare_parameter('recorded_route_auto_join', False).value
        if self.recorded_route_auto_join and (self.recorded is None or
                                              self.recorded_alternative is None):
            raise ValueError('SGLC automatic join requires the long and lower-landing routes')
        sglc_goal = self.declare_parameter('sglc_goal', False).value
        if sglc_goal and (not self.drive or not self.recorded_route_auto_join):
            raise ValueError('SGLC goal selection requires the audited drive routes')
        self.sglc_auto_lorong = self.declare_parameter('sglc_auto_lorong', False).value
        self.sglc_confirm_indoor = self.declare_parameter('sglc_confirm_indoor', False).value
        if self.sglc_auto_lorong and not sglc_goal:
            raise ValueError('AUTO penuh SGLC memerlukan sglc_goal')
        if self.sglc_confirm_indoor and not self.sglc_auto_lorong:
            raise ValueError('Konfirmasi tujuan dalam memerlukan AUTO lorong SGLC')
        self.sglc_goal_path = self.recorded if sglc_goal else None
        self.sglc_ramp_alternative = self.recorded_alternative if sglc_goal else None
        indoor = np.asarray(self.declare_parameter('sglc_indoor_poses', [0.]).value)
        self.sglc_indoor_path = None if np.array_equal(indoor, [0.]) else indoor.reshape(-1, 3)
        if self.sglc_indoor_path is not None and (not sglc_goal or len(self.sglc_indoor_path) < 3
                                                 or not np.isfinite(self.sglc_indoor_path).all()):
            raise ValueError('SGLC indoor goals require a valid audited route')
        access_text = self.declare_parameter('sglc_access_paths_json', '[]').value
        self.sglc_access_paths = tuple(np.asarray(path, dtype=float) for path in json.loads(access_text))
        if sglc_goal and (self.sglc_indoor_path is None or not self.sglc_access_paths
                         or len(self.sglc_access_paths) != len(self.sglc_ramp_candidates) or any(
                path.ndim != 2 or path.shape[1] != 3 or len(path) < 3 or not np.isfinite(path).all()
                or not np.allclose(path[-1], self.sglc_indoor_path[0], atol=1e-7, rtol=0.)
                for path in self.sglc_access_paths)):
            raise ValueError('SGLC requires a checked access path to the indoor doorway')
        self.sglc_mission_routes = ()
        self.sglc_action_routes = ()
        self.sglc_action_suffixes = ()
        self.sglc_selected_route_index = 0
        self.sglc_preview_route = None
        self.sglc_spin_pose = None
        self.sglc_spin_yaw = None
        self.indoor_arrival = None
        self.sglc_stage = 'route'
        self.recorded_controller_id = 'FollowPath'
        self.recorded_navigate = None
        self.recorded_approach_start = None
        self.recorded_approach_route = None
        self.recorded_approach_retry_at = 0.
        self.recorded_approach_failed = set()
        self.recorded_approach_pose = None
        self.recorded_approach_candidate_index = None
        self.joined_recorded = None
        self.post_route_goal = None
        self.recorded_route_done = False
        loop = self.declare_parameter('loop_path_poses', [0.]).value
        self.loop = None if len(loop) == 1 else np.asarray(loop).reshape(-1, 3)
        self.loop_complete = False
        self.recorded_grid = None
        self.recorded_floor = None
        self.post_goal_navigate = None
        if self.loop is not None:
            goals = self.declare_parameter('loop_goal_poses', [0.]).value
            self.loop_goals = np.asarray(goals).reshape(-1, 3)
            if (self.recorded is not None or not np.isfinite(self.loop).all()
                    or not np.isfinite(self.loop_goals).all()):
                raise ValueError('Invalid Lingkar Teknik route')
            self.loop_plan = ActionClient(self, ComputePathThroughPoses, '/compute_path_through_poses')
            self.loop_plan_start = None
            self.loop_goal_start = None
            self.loop_waiting_alignment = False
            self.loop_retry_at = 0.
            self.navigate = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        elif self.recorded is None:
            self.navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        else:
            self.recorded_hash = self.declare_parameter('recorded_grid_sha256', '').value
            self.recorded_geometry = np.asarray(
                self.declare_parameter('recorded_grid_geometry', [0.]).value)
            self.recorded_bounds = np.asarray(
                self.declare_parameter('recorded_footprint_bounds', [0.]).value).reshape(2, 2)
            if (len(self.recorded) < 3 or not np.isfinite(self.recorded).all()
                    or len(self.recorded_hash) != 64 or self.recorded_geometry.shape != (5,)
                    or not np.isfinite(self.recorded_geometry).all()
                    or not np.isfinite(self.recorded_bounds).all()):
                raise ValueError('Incomplete recorded route configuration')
            floor_map = self.declare_parameter('recorded_floor_map_directory', '').value
            floor_hash = self.declare_parameter('recorded_floor_grid_sha256', '').value
            if floor_map:
                floor, geometry, _ = recorded_occupancy(floor_map)
                if (not np.array_equal(geometry, self.recorded_geometry)
                        or sha256(floor.tobytes()).hexdigest() != floor_hash):
                    raise ValueError('Floor map changed after route validation')
                self.recorded_floor = floor
            self.navigate = ActionClient(self, FollowPath, '/follow_path')
            self.spin = ActionClient(self, Spin, '/spin')
            if sglc_goal:
                self.recorded_navigate = self.navigate
                self.navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')
                self.post_goal_navigate = self.navigate
                self.recorded = None
                if self.sglc_auto_lorong and not self.sglc_confirm_indoor:
                    self.set_sglc_mission(trim_poses_at_distance(
                        self.sglc_indoor_path, SGLC_INDOOR_TARGET_DISTANCE_M))
            elif self.recorded_route_auto_join:
                self.post_goal_navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path = self.create_publisher(Path, '/navigation/preview_path', retained)
        self.goal_pub = self.create_publisher(PoseStamped, '/dteti/selected_goal', retained)
        self.ready = self.create_publisher(Bool, '/autonomy/ready', 1)
        self.demand = self.create_publisher(TwistStamped, '/autonomy/normalized_demand', 1)
        self.start_status_pub = self.create_publisher(
            String, '/navigation/start_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sglc_phase_pub = self.create_publisher(String, '/navigation/sglc_phase', 1)
        if self.sglc_confirm_indoor:
            self.indoor_candidate = None
            self.indoor_preview = self.create_publisher(PoseStamped, '/navigation/sglc_indoor_preview', 1)
            self.create_subscription(PointStamped, '/navigation/sglc_indoor_pick', self.pick_indoor, 1)
            self.create_service(Trigger, '/navigation/sglc_indoor_confirm', self.confirm_indoor)
        self.last_start_status = None
        self.last_sglc_phase = None
        self.requested_goal = self.goal = None
        self.plan_future = None
        self.plan_handle = None
        self.plan_result = None
        self.plan_revision = None
        self.plan_retry_at = 0.
        self.plan_retries = 0
        self.planned = False
        self.revision = 0
        self.authorization = False
        self.request_time = None
        self.odom = self.cloud = self.velocity = None
        self.costmap = self.occupancy = None
        self.nav_future = self.nav_handle = self.nav_result = None
        self.nav_revision = None
        self.completed_goal_revision = None
        self.nav_cancel_pending = False
        self.nav_started = None
        self.last_navigation_velocity = None
        self.pose_pause_since = None
        self.pose_pause_timeout_s = POSE_PAUSE_S
        self.used = True
        self.create_subscription(PoseStamped, '/goal_pose', self.select, 1)
        if self.unified_goals:
            self.create_subscription(PoseStamped, '/navigation/web_goal', self.select_web_goal, 1)
            self.create_subscription(Path, '/plan', self.publish_active_plan, 1)
        self.create_subscription(String, '/navigation/localization_status', self.receive_localization,
                                 retained)
        if not self.gps_primary:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reseed, 1)
        self.create_subscription(Odometry, '/navigation/odom', self.receive_odom, 1)
        self.create_subscription(PointCloud2, '/navigation/lidar_returns', self.receive_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/autonomy/requested', self.authorize, 1)
        self.create_subscription(Twist, '/navigation/collision_checked', self.receive_velocity, 1)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(
            Costmap, '/global_costmap/costmap_raw', self.receive_costmap,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/map', self.receive_map, retained)
        self.create_timer(.05, self.tick)
        self.create_timer(1., self.publish_start_status)
        self.create_timer(1., self.publish_sglc_phase)
        if self.loop is not None:
            self.publish_loop_preview()
            self.get_logger().info('Rute keliling Teknik siap direncanakan dari pose kursi. Tunggu LOOP_READY sebelum Y.')
        elif self.sglc_goal_path is not None:
            x, y, yaw = self.sglc_goal_path[-1]
            self.sglc_target_pub = self.create_publisher(PoseStamped, '/navigation/sglc_p3', retained)
            self.sglc_target_pub.publish(self.path_from_poses(self.sglc_goal_path[-1:]).poses[0])
            self.get_logger().info(f'Pilih 2D Goal Pose di lorong SGLC atau pilih P3 '
                                   f'({x:.2f}, {y:.2f}) dengan arah {math.degrees(yaw):.0f}°.')
            if self.sglc_indoor_path is not None:
                self.sglc_indoor_target_pub = self.create_publisher(
                    PoseStamped, '/navigation/sglc_indoor_goal', retained)
                poses = self.path_from_poses(self.sglc_indoor_path)
                if self.sglc_confirm_indoor:
                    self.indoor_path_pub = self.create_publisher(
                        Path, '/navigation/sglc_indoor_path', retained)
                    self.indoor_path_pub.publish(poses)
                target = (trim_poses_at_distance(
                    self.sglc_indoor_path, SGLC_INDOOR_TARGET_DISTANCE_M)[-1:]
                    if self.sglc_auto_lorong else self.sglc_indoor_path[-1:])
                self.sglc_indoor_target_pub.publish(self.path_from_poses(target).poses[0])
                self.sglc_door_pub = self.create_publisher(PoseStamped, '/navigation/sglc_door', retained)
                self.sglc_door_pub.publish(poses.poses[0])
        elif self.recorded_route_auto_join:
            self.get_logger().info(
                'Rute SGLC terpadu siap. Posisi di pendekatan atau kaki tanjakan '
                'dipilih otomatis, lalu kursi mengikuti tanjakan sampai P3.')
        elif self.recorded_auto_approach:
            self.get_logger().info('Setelah pose tervalidasi, Nav2 mencari rute menuju awal pendekatan SGLC.')
        elif self.recorded is not None:
            self.get_logger().info('Sejajarkan kursi dengan awal jalur dan tunggu REPLAY_START_READY.')
        else:
            self.get_logger().info('Ready to preview RViz goals' if not self.drive else
                                   'Select a new goal in RViz, then request AUTO with Y')

    def fresh_stamp(self, stamp, max_age):
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        return -.05 <= age <= max_age

    def set_sglc_mission(self, indoor_prefix):
        self.sglc_mission_routes = tuple(
            np.vstack((access, indoor_prefix[1:])) for access in self.sglc_access_paths)
        action_routes, suffixes = [], []
        for route in self.sglc_mission_routes:
            prefix, suffix, spin_yaw = split_sglc_hairpin(
                route, getattr(self, 'recorded_grid', None),
                getattr(self, 'recorded_geometry', None), getattr(self, 'recorded_bounds', None))
            action_routes.append(prefix)
            suffixes.append((suffix, spin_yaw))
        self.sglc_action_routes = tuple(action_routes)
        self.sglc_action_suffixes = tuple(suffixes)
        self.recorded, *alternatives = self.sglc_action_routes
        self.recorded_alternative = alternatives[0] if alternatives else None
        self.sglc_selected_route_index = 0
        self.sglc_spin_yaw = self.sglc_action_suffixes[0][1]
        self.sglc_preview_route = self.sglc_mission_routes[0]
        self.sglc_spin_pose = (self.path_from_poses(self.recorded[-1:]).poses[0]
                               if self.sglc_spin_yaw is not None else None)
        self.sglc_stage = 'route'
        self.recorded_controller_id = 'SglcRamp' if getattr(self, 'unified_goals', False) else 'FollowPath'

    def reset_recorded_approach(self):
        self.joined_recorded = self.recorded_approach_start = self.recorded_approach_route = None
        self.recorded_approach_retry_at = 0.
        self.recorded_approach_failed.clear()
        self.recorded_approach_pose = self.recorded_approach_candidate_index = None

    def select_web_goal(self, goal):
        self.select(goal, web=True)

    def select(self, goal, *, web=False):
        unified = getattr(self, 'unified_goals', False)
        if unified and (self.authorization or self.recorded_grid is None
                        or not self.start_is_free(time.monotonic())):
            self.get_logger().info('Pilih goal ketika MANUAL dan posisi di sel bebas.')
            return
        self.automatic_preview = False
        post_route = (self.sglc_goal_path is None and self.recorded_route_auto_join
                      and self.recorded is not None)
        if self.sglc_goal_path is None and not post_route and (
                self.recorded is not None or self.loop is not None):
            self.get_logger().warning('Sesi memakai rute tersimpan. Tujuan bebas RViz dinonaktifkan.')
            return
        p, q = goal.pose.position, goal.pose.orientation
        if (goal.header.frame_id != 'map'
                or not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))
                or not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
            self.get_logger().warning('Goal rejected: use map frame and a finite unit orientation.')
            return
        if getattr(self, 'sglc_confirm_indoor', False):
            if self.sglc_stage == 'route' and self.recorded is None and not self.authorization:
                if self.recorded_grid is None or self.count_publishers('/map') != 1:
                    self.get_logger().info('Tunggu sampai Nav2 menerima peta Manual V2 yang cocok.')
                    return
                clicked = np.array([p.x, p.y])
                _, offset = path_to_clicked_position(self.sglc_indoor_path, clicked)
                near_p3 = np.linalg.norm(clicked - self.sglc_goal_path[-1, :2]) <= SGLC_GOAL_RADIUS_M
                if near_p3 or offset <= self.goal_snap_radius:
                    self.revision += 1
                    self.set_sglc_mission(trim_poses_at_distance(
                        self.sglc_indoor_path, SGLC_INDOOR_TARGET_DISTANCE_M))
                    self.get_logger().info('SGLC dipilih. Tunggu SGLC_START_READY sebelum menekan Y.')
                    return
            self.get_logger().info('Pilih P3 atau garis lorong SGLC. Gunakan Publish Point setelah tiba.')
            return
        self.revision += 1
        if post_route:
            self.completed_goal_revision = None
            self.post_route_goal = deepcopy(goal)
            self.cancel()
            self.planned = True
            self.get_logger().info(
                f'Goal RViz disimpan untuk tahap setelah P3: ({p.x:.2f}, {p.y:.2f}).')
            return
        self.requested_goal, self.goal, self.planned = goal, None, False
        self.plan_retry_at = 0.
        self.plan_retries = 0
        self.clear_preview_path()
        self.cancel()
        if self.sglc_goal_path is None:
            return
        self.recorded = self.recorded_alternative = None
        self.sglc_mission_routes = self.sglc_action_routes = self.sglc_action_suffixes = ()
        self.sglc_preview_route = self.sglc_spin_pose = self.sglc_spin_yaw = None
        self.indoor_arrival = None
        self.sglc_stage = 'route'
        self.post_route_goal = None
        self.recorded_route_done = False
        self.recorded_controller_id = 'SglcRamp' if unified else 'FollowPath'
        self.reset_recorded_approach()
        if self.sglc_indoor_path is not None:
            prefix, offset = path_to_clicked_position(self.sglc_indoor_path, np.array([p.x, p.y]))
            if offset <= SGLC_INDOOR_GOAL_TOLERANCE_M:
                self.requested_goal = None
                if offset > self.goal_snap_radius:
                    self.get_logger().warning('Goal SGLC terlalu jauh dari jalur lorong yang diaudit.')
                    return
                if web and len(prefix) > 1:
                    yaw = math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2.*(q.y*q.y + q.z*q.z))
                    self.indoor_arrival = (*prefix[-1, :2], yaw)
                if unified:
                    current = self.loop_start_pose()
                    if current is not None:
                        here, error = path_to_clicked_position(self.sglc_indoor_path, np.asarray(current[:2]))
                        if len(here) >= 3 and error <= self.goal_snap_radius:
                            route = select_route_suffix((prefix,), current[:2], current[2],
                                                        max_distance=.30)
                            if (route is not None and np.linalg.norm(route[-1, :2] - current[:2]) > .50
                                    and self.recorded_pose_is_clear(time.monotonic(), starting=True, route=route)):
                                self.recorded = route
                                self.sglc_stage = 'indoor_goal'
                                self.recorded_controller_id = 'SglcIndoor'
                            else:
                                self.get_logger().info('Pilih titik lebih jauh di depan pada lorong yang bebas.')
                            return
                self.set_sglc_mission(prefix)
                self.get_logger().info('Goal lorong SGLC dipilih. Tunggu SGLC_START_READY sebelum Y.')
                return

        x, y, heading = self.sglc_goal_path[-1]
        if math.hypot(p.x - x, p.y - y) <= SGLC_GOAL_RADIUS_M:
            self.requested_goal = None
            yaw = math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2.*(q.y*q.y + q.z*q.z))
            if abs(wrapped(yaw - heading)) > SGLC_GOAL_HEADING_RAD:
                self.get_logger().warning('Arah goal P3 harus sesuai panah di RViz.')
                return
            self.recorded = self.sglc_goal_path
            self.recorded_alternative = self.sglc_ramp_alternative
            self.get_logger().info('Goal P3 dipilih. Tunggu SGLC_START_READY sebelum menekan Y.')

    def pick_indoor(self, clicked):
        point = clicked.point
        if (self.sglc_stage != 'indoor_waiting' or clicked.header.frame_id != 'map'
                or not np.isfinite([point.x, point.y]).all()):
            return
        self.indoor_candidate = None
        prefix, offset = path_to_clicked_position(self.sglc_indoor_path, np.array([point.x, point.y]))
        if offset <= self.goal_snap_radius:
            self.indoor_candidate = prefix
        # An empty frame tells the confirmation window to clear a previous pick.
        marker = (self.path_from_poses(prefix[-1:]).poses[0] if self.indoor_candidate is not None
                  else PoseStamped())
        self.indoor_preview.publish(marker)

    def confirm_indoor(self, _, response):
        response.message = 'Pilih titik pada lintasan lorong di RViz setelah kursi tiba.'
        if self.sglc_stage != 'indoor_waiting' or self.indoor_candidate is None:
            return response
        now = time.monotonic()
        if self.authorization:
            response.message = 'Tekan X pada gamepad untuk ke manual, lalu klik Konfirmasi.'
            return response
        current = self.loop_start_pose()
        if current is None:
            response.message = 'Tunggu sampai pose LiDAR tersedia.'
            return response
        route = select_route_suffix(
            (self.indoor_candidate,), current[:2], current[2], max_distance=.30)
        if (route is None or np.linalg.norm(route[-1, :2] - current[:2]) <= .50
                or not self.recorded_pose_is_clear(now, starting=True, route=route)):
            response.message = 'Pilih titik lebih jauh di depan pada jalur lorong yang bebas.'
            return response
        self.cancel()
        self.revision += 1
        self.recorded = route
        self.recorded_alternative = None
        self.recorded_route_done = False
        self.reset_recorded_approach()
        self.sglc_mission_routes = self.sglc_action_routes = self.sglc_action_suffixes = ()
        self.sglc_preview_route = self.sglc_spin_pose = self.sglc_spin_yaw = None
        self.sglc_stage = 'indoor_goal'
        self.recorded_controller_id = 'SglcIndoor'
        self.planned = True
        self.indoor_candidate = None
        path = self.path_from_poses(route)
        self.path.publish(path)
        self.goal_pub.publish(path.poses[-1])
        response.success = True
        response.message = 'Tujuan lorong dikonfirmasi. Tekan Y pada gamepad untuk mulai.'
        return response

    def reseed(self, _):
        indoor_reseed = False
        if getattr(self, 'sglc_confirm_indoor', False):
            self.indoor_candidate = None
            indoor_reseed = self.sglc_stage in ('indoor_waiting', 'indoor_goal', 'indoor_complete')
            if indoor_reseed:
                self.recorded = None
                self.sglc_mission_routes = self.sglc_action_routes = self.sglc_action_suffixes = ()
                self.indoor_preview.publish(PoseStamped())
        self.entries_tried.clear()
        self.automatic_preview = False
        self.odom = None
        self.revision += 1
        self.requested_goal = self.goal = None
        self.planned = False
        self.reset_recorded_approach()
        self.post_route_goal = None
        self.recorded_route_done = False
        self.sglc_stage = 'indoor_waiting' if indoor_reseed else 'route'
        self.indoor_arrival = None
        self.sglc_spin_yaw = (self.sglc_action_suffixes[0][1]
                              if self.sglc_action_suffixes else None)
        if self.sglc_goal_path is not None and not self.sglc_mission_routes:
            self.recorded = None
        if self.loop is None:
            self.clear_preview_path()
        self.cancel()

    def clear_preview_path(self):
        self.path.publish(Path(header=Header(
            frame_id='map', stamp=self.get_clock().now().to_msg())))

    def publish_active_plan(self, path):
        if (self.recorded is not None or self.nav_handle is None or self.goal is None
                or self.nav_revision != self.revision or path.header.frame_id != 'map'
                or not path.poses or not self.fresh_stamp(path.header.stamp, 1.)):
            return
        end, goal = path.poses[-1].pose.position, self.goal.pose.position
        if math.hypot(end.x - goal.x, end.y - goal.y) <= .30:
            self.path.publish(path)

    def cancel(self):
        self.used, self.velocity = True, None
        self.pose_pause_since = None
        self.pose_pause_timeout_s = POSE_PAUSE_S
        if self.nav_future is not None:
            self.nav_cancel_pending = True
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def authorize(self, msg):
        valid = msg.data and self.count_publishers('/autonomy/requested') == 1
        if valid and not self.authorization:
            if self.loop is not None:
                finished = self.loop_complete
            elif (self.recorded is not None and not self.recorded_auto_approach
                  and not self.recorded_route_auto_join):
                finished = self.nav_revision == self.revision
            else:
                # A new operator request can retry a canceled goal after recovery.
                finished = self.completed_goal_revision == self.revision
            self.used = not self.planned or finished
        if not valid:
            self.cancel()
        self.authorization = valid
        self.request_time = time.monotonic() if valid else None

    def receive_odom(self, msg):
        if msg.child_frame_id == 'base_link' and self.fresh_stamp(msg.header.stamp, .45):
            self.odom = time.monotonic()

    def receive_localization(self, msg):
        tracking = 'GPS_TRACKING' if self.gps_primary else 'TRACKING'
        was_waiting = self.localization_state == LIDAR_WAIT_STATUS
        self.localization_state = msg.data or (
            'WAITING_FOR_GPS_LOCALIZATION' if self.gps_primary else 'WAITING_FOR_SEED')
        if msg.data != tracking or was_waiting:
            self.odom = None

    def receive_cloud(self, msg):
        if (msg.width * msg.height > 100 and msg.header.frame_id == 'livox_frame'
                and self.fresh_stamp(msg.header.stamp, .4)):
            self.cloud = time.monotonic()

    def receive_velocity(self, msg):
        values = msg.linear.x, msg.angular.z
        other = msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y
        reverse_ok = self.allow_auto_reverse and -self.reverse_limit_mps <= values[0] < 0.
        if getattr(self, 'unified_goals', False):
            reverse_ok = reverse_ok and self.recorded is None and self.nav_handle is not None
        valid = (all(map(math.isfinite, values)) and all(v == 0. for v in other)
                 and (values[0] >= 0. or reverse_ok)
                 and self.count_publishers('/navigation/collision_checked') == 1)
        self.velocity = (*values, time.monotonic()) if valid else None

    def receive_costmap(self, msg):
        self.costmap = msg, time.monotonic()

    def receive_map(self, msg):
        self.occupancy = msg
        if self.drive:
            grid = self.checked_map_grid(msg, self.static_geometry, self.static_hash)
            self.static_map_ok = grid is not None
        if self.recorded is not None or self.sglc_goal_path is not None:
            self.recorded_grid = self.checked_map_grid(msg, self.recorded_geometry, self.recorded_hash)
            if self.recorded_grid is not None and self.recorded_floor is not None:
                self.recorded_grid = np.where(self.recorded_floor == 0, self.recorded_grid, -1)

    @staticmethod
    def checked_map_grid(msg, geometry, expected_hash):
        info = msg.info
        values = np.asarray(msg.data, dtype=np.int8)
        o = info.origin
        if (msg.header.frame_id == 'map' and len(values) == info.width * info.height
                and np.allclose([info.width, info.height, info.resolution, o.position.x, o.position.y],
                                geometry, rtol=0., atol=1e-6)
                and abs(o.orientation.w) > .99999
                and sha256(values.tobytes()).hexdigest() == expected_hash):
            return values.reshape(info.height, info.width)
        return None

    def recorded_pose_is_clear(self, now, starting, route=None):
        if self.recorded_grid is None or not self.start_is_free(now):
            return False
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return False
        if not self.fresh_stamp(transform.header.stamp, .45):
            return False
        pose, q = transform.transform.translation, transform.transform.rotation
        if not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01:
            return False
        xy = np.array([pose.x, pose.y])
        yaw = math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y*q.y + q.z*q.z))
        if not np.isfinite([*xy, yaw]).all():
            return False
        if route is None:
            route = self.recorded if self.joined_recorded is None else self.joined_recorded
        if not near_route(route, xy, yaw, starting):
            if starting:
                distance = float(np.linalg.norm(route[0, :2] - xy))
                angle = route[0, 2] - yaw
                heading_error = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
                self.get_logger().info(
                    f'Pose tersedia. Awal ruas rekaman berjarak {distance:.2f} m '
                    f'dengan selisih arah {heading_error:+.0f} derajat.',
                    throttle_duration_sec=5.)
            return False
        _, _, resolution, ox, oy = self.recorded_geometry
        origin = np.array([ox, oy])
        if starting:
            grid = self.costmap[0]
            m = grid.metadata
            if not np.allclose([m.size_x, m.size_y, m.resolution, m.origin.position.x,
                                m.origin.position.y], self.recorded_geometry, rtol=0., atol=1e-6):
                return False
            col, row = np.floor((route[:, :2] - origin) / resolution).astype(int).T
            inside = (col >= 0) & (col < m.size_x) & (row >= 0) & (row < m.size_y)
            if not inside.all():
                self.get_logger().warning('Jalur rekaman keluar batas costmap.', throttle_duration_sec=3.)
                return False
            static = self.recorded_grid[row, col]
            live = np.asarray(grid.data)[row * m.size_x + col]
            blocked = np.flatnonzero((static != 0) | (live >= 253))
            if blocked.size:
                i = blocked[0]
                # Include nearby lethal cells to distinguish mapped walls from
                # live-only observations when a route hits an inflation cell.
                x0, y0 = max(0, col[i] - 2), max(0, row[i] - 2)
                patch = np.asarray(grid.data).reshape(m.size_y, m.size_x)[
                    y0:row[i] + 3, x0:col[i] + 3]
                yy, xx = np.nonzero(patch == 254)
                obstacles = [(int(x), int(y), int(self.recorded_grid[y, x]))
                             for x, y in zip(xx + x0, yy + y0)]
                self.get_logger().warning(
                    f'Jalur ditolak di map ({route[i, 0]:.2f}, {route[i, 1]:.2f}) '
                    f'sel ({col[i]}, {row[i]}), statis={static[i]}, costmap={live[i]}. '
                    f'Tetangga biaya 254 (kolom, baris, statis): {obstacles}',
                    throttle_duration_sec=3.)
                return False
            # When the operator is a few decimetres before the first audited
            # pose, validate the short connector against the static map before
            # publishing REPLAY_START_READY. This widens alignment tolerance
            # without allowing a connector through a hard occupied cell.
            first = np.asarray(route[0], dtype=float)
            current = np.array([xy[0], xy[1], yaw], dtype=float)
            if np.linalg.norm(first[:2] - current[:2]) > .02 and not swept_path_is_free(
                    self.recorded_grid, self.recorded_geometry, self.recorded_bounds,
                    np.vstack((current, first)), spacing=.02):
                return False
        return footprint_is_free(self.recorded_grid, origin, resolution, xy, yaw,
                                 self.recorded_bounds)

    def path_from_poses(self, points):
        path = Path(header=Header(frame_id='map', stamp=self.get_clock().now().to_msg()))
        for x, y, yaw in points:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.)
            pose.pose.orientation.w = math.cos(yaw / 2.)
            path.poses.append(pose)
        return path

    @staticmethod
    def poses_from_path(path):
        """Convert a Nav2 path to finite map-frame ``(x, y, yaw)`` poses."""
        if path.header.frame_id != 'map' or len(path.poses) < 2:
            return None
        poses = []
        for stamped in path.poses:
            p, q = stamped.pose.position, stamped.pose.orientation
            if (stamped.header.frame_id not in ('', 'map')
                    or not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w)))
                    or not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
                return None
            yaw = math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2.*(q.y*q.y + q.z*q.z))
            poses.append((p.x, p.y, yaw))
        result = np.asarray(poses, dtype=float)
        return result if np.isfinite(result).all() else None

    def update_recorded_preview(self, now):
        if self.nav_handle is not None or self.nav_future is not None or self.nav_result is not None:
            return
        if self.completed_goal_revision == self.revision:
            return
        previous = self.joined_recorded
        direct = self.recorded_pose_is_clear(now, starting=True, route=self.recorded)
        indoor_leg = getattr(self, 'sglc_stage', None) == 'indoor_goal'
        if not indoor_leg and (self.recorded_route_auto_join or getattr(self, 'ramp_entry', False)):
            if self.joined_recorded is not None and not self.recorded_pose_is_clear(
                    now, starting=True, route=self.joined_recorded):
                self.joined_recorded = None
            if not direct and self.joined_recorded is None and self.start_is_free(now):
                current = self.loop_start_pose()
                if current is not None:
                    candidates = self.sglc_action_routes or self.sglc_mission_routes or self.sglc_ramp_candidates or tuple(
                        route for route in (self.recorded, self.recorded_alternative)
                        if route is not None)
                    # A 2D pose can overlap an upper landing on another level.
                    # Only allow initial joins on the surveyed approach/ascent.
                    join_limits = ([len(ramp) - 3 for ramp in candidates]
                                   if self.sglc_mission_routes else None)
                    selected = select_route_suffix(
                        candidates, current[:2], current[2], join_limits=join_limits)
                    if (selected is not None and self.recorded_pose_is_clear(
                            now, starting=True, route=selected)):
                        self.joined_recorded = selected
                        if self.sglc_action_suffixes:
                            first = selected[0, :2]
                            self.sglc_selected_route_index = min(
                                range(len(candidates)),
                                key=lambda i: float(np.min(np.linalg.norm(
                                    candidates[i][:, :2] - first, axis=1))))
                            self.sglc_spin_yaw = self.sglc_action_suffixes[
                                self.sglc_selected_route_index][1]
                            self.sglc_spin_pose = (self.path_from_poses(
                                selected[-1:]).poses[0] if self.sglc_spin_yaw is not None else None)
                            self.sglc_preview_route = self.sglc_mission_routes[
                                self.sglc_selected_route_index]
                        self.get_logger().info(
                            'Pose cocok dengan jalur pendekatan SGLC yang diaudit.')
        if self.recorded_auto_approach and not indoor_leg:
            self.update_recorded_approach(now, direct)
        ready = direct or self.joined_recorded is not None
        if ready and (not self.planned or previous is not self.joined_recorded):
            route = self.recorded if self.joined_recorded is None else self.joined_recorded
            preview = getattr(self, 'sglc_preview_route', None)
            if preview is None:
                preview = route
            path = self.path_from_poses(preview)
            self.path.publish(path)
            self.goal_pub.publish(path.poses[-1])
        elif not ready and self.planned:
            self.clear_preview_path()
        self.planned = ready

    def join_recorded_approach(self, path, route=None):
        poses = NavigationGoal.poses_from_path(path)
        route = self.recorded if route is None else route
        if poses is None or route is None or not near_route(
                route, poses[-1, :2], poses[-1, 2], starting=True):
            return None
        prefix = poses[:-1] if np.linalg.norm(route[0, :2] - poses[-1, :2]) < 1e-5 else poses
        if (getattr(self, 'sglc_mission_routes', ()) or getattr(self, 'ramp_entry', False)) and not swept_path_is_free(
                self.recorded_grid, self.recorded_geometry, self.recorded_bounds,
                np.vstack((prefix, route[0])), spacing=.025):
            return None
        return np.vstack((prefix, route))

    def update_recorded_approach(self, now, direct):
        retry_delay = self.ramp_retry_s if getattr(self, 'ramp_entry', False) else 3.

        current = (self.loop_start_pose()
                   if not direct and self.recorded_grid is not None and self.start_is_free(now)
                   else None)
        if self.joined_recorded is not None and (direct or not self.recorded_pose_is_clear(
                now, starting=True, route=self.joined_recorded)):
            self.joined_recorded = None

        if self.plan_future is not None and self.plan_future.done():
            handle = self.plan_future.result()
            self.plan_future = None
            if handle.accepted:
                self.plan_result = handle.get_result_async()
            elif self.plan_revision == self.revision:
                if self.recorded_approach_candidate_index is not None:
                    self.recorded_approach_failed.add(self.recorded_approach_candidate_index)
                self.recorded_approach_retry_at = now + retry_delay
        if self.plan_result is not None and self.plan_result.done():
            result = self.plan_result.result()
            self.plan_result = None
            if (current is not None and self.joined_recorded is None
                    and self.recorded_approach_start is not None and self.plan_revision == self.revision
                    and near_route(self.recorded_approach_start, current[:2], current[2], starting=True)):
                route = (self.join_recorded_approach(result.result.path, self.recorded_approach_route)
                         if result.status == GoalStatus.STATUS_SUCCEEDED else None)
                if route is not None and self.recorded_pose_is_clear(now, starting=True, route=route):
                    self.joined_recorded = route
                    if (getattr(self, 'sglc_action_suffixes', ())
                            and self.recorded_approach_candidate_index is not None):
                        index = int(self.recorded_approach_candidate_index)
                        if index < len(self.sglc_action_suffixes):
                            self.sglc_selected_route_index = index
                            self.sglc_spin_yaw = self.sglc_action_suffixes[index][1]
                            self.sglc_spin_pose = (self.path_from_poses(
                                route[-1:]).poses[0] if self.sglc_spin_yaw is not None else None)
                            self.sglc_preview_route = self.sglc_mission_routes[index]
                    self.get_logger().info('Sambungan Nav2 ke awal rute SGLC siap.')
                else:
                    if self.recorded_approach_candidate_index is not None:
                        self.recorded_approach_failed.add(self.recorded_approach_candidate_index)
                    self.recorded_approach_retry_at = now + retry_delay
                    self.get_logger().warning('Nav2 belum menemukan sambungan bebas ke awal rute SGLC.')

        if (current is not None and self.joined_recorded is None
                and self.plan_future is None and self.plan_result is None
                and now >= self.recorded_approach_retry_at and self.plan.server_is_ready()):
            self.recorded_approach_start = np.asarray([current])
            if getattr(self, 'ramp_entry', False):
                joined = ramp_entry_path(self.recorded, current, self.recorded_grid,
                                         self.recorded_geometry, self.recorded_bounds)
                if joined is not None and self.recorded_pose_is_clear(now, starting=True, route=joined):
                    self.joined_recorded = joined
                    self.get_logger().info('Sambungan maju ke tanjakan siap.')
                    return
                base = select_route_suffix((self.recorded,), current[:2], current[2])
                if base is not None and self.costmap is not None:
                    msg = self.costmap[0]
                    m = msg.metadata
                    geom = [m.size_x, m.size_y, m.resolution, m.origin.position.x, m.origin.position.y]
                    if np.allclose(geom, self.recorded_geometry, rtol=0., atol=1e-6):
                        live = np.asarray(msg.data).reshape(m.size_y, m.size_x)
                        variant = ramp_lateral_path(base, self.recorded_grid, live,
                                                    self.recorded_geometry, self.recorded_bounds)
                        if variant is not None and self.recorded_pose_is_clear(
                                time.monotonic(), starting=True, route=variant):
                            self.joined_recorded = variant
                            self.get_logger().info('Jalur samping tanjakan lolos pemeriksaan tapak.')
                            return
            candidates = (getattr(self, 'sglc_action_routes', ())
                          or getattr(self, 'sglc_mission_routes', ())
                          or getattr(self, 'sglc_ramp_candidates', ()) or (self.recorded,))
            if getattr(self, 'ramp_entry', False) and len(candidates) == 1:
                candidates = ramp_planner_entries(candidates[0], current)
                if len(candidates) == 1:
                    msg = self.costmap[0]
                    m = msg.metadata
                    geometry = [m.size_x, m.size_y, m.resolution,
                                m.origin.position.x, m.origin.position.y]
                    if np.allclose(geometry, self.recorded_geometry, rtol=0., atol=1e-6):
                        live = np.asarray(msg.data).reshape(m.size_y, m.size_x)
                        candidates.extend(ramp_flat_entries(
                            self.recorded, self.recorded_grid, geometry, self.recorded_bounds, live))
                # Indices of downstream entries move with the nearest pose.
                # Track attempts by waypoint rather than list position.
            # Order by distance to the start of each surveyed approach.
            # Each connector must pass Nav2 and the footprint checks.
            pose = np.asarray(current, dtype=float)
            if (self.recorded_approach_pose is None
                    or np.linalg.norm(pose[:2] - self.recorded_approach_pose[:2]) > .30
                    or abs(wrapped(pose[2] - self.recorded_approach_pose[2])) > .35):
                self.recorded_approach_failed.clear()
                self.recorded_approach_pose = pose.copy()
            ordered = sorted(enumerate(candidates), key=lambda item: math.hypot(
                item[1][0, 0] - current[0], item[1][0, 1] - current[1]))
            if getattr(self, 'ramp_entry', False) and not getattr(self, 'sglc_action_suffixes', ()):
                ordered = [(len(self.recorded) - len(route), route) for _, route in ordered]
            available = [item for item in ordered if item[0] not in self.recorded_approach_failed]
            if not available:
                # Re-test the nearest audited connector after all candidates
                # have been rejected; the live costmap may have changed.
                self.recorded_approach_failed.clear()
                available = ordered
            self.recorded_approach_candidate_index, self.recorded_approach_route = available[0]
            if getattr(self, 'ramp_entry', False):
                entry = self.recorded_approach_route[0]
                self.get_logger().info(f'Mencoba sambungan tanjakan ke ({entry[0]:.2f}, {entry[1]:.2f}).')
            self.plan_revision = self.revision
            start, goal = self.path_from_poses(
                [current, self.recorded_approach_route[0]]).poses
            self.plan_future = self.plan.send_goal_async(ComputePathToPose.Goal(
                start=start, goal=goal, use_start=True,
                planner_id='SglcApproach' if getattr(self, 'unified_goals', False) else 'GridBased'))

    def loop_start_pose(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if not self.fresh_stamp(tf.header.stamp, .45):
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        pose = (p.x, p.y, yaw)
        return pose if all(map(math.isfinite, pose)) else None

    def update_loop_preview(self, now):
        if (self.loop_complete or self.nav_handle is not None or self.nav_future is not None
                or self.nav_result is not None):
            return
        current = self.loop_start_pose() if self.start_is_free(now) else None
        same_start = False
        if current is not None and self.loop_plan_start is not None:
            x, y, yaw = self.loop_plan_start
            same_start = (math.hypot(current[0] - x, current[1] - y) <= .30
                          and abs(math.remainder(current[2] - yaw, 2 * math.pi)) <= .25)
        if self.planned and not same_start:
            self.planned = False
            self.clear_preview_path()

        if self.plan_future is not None and self.plan_future.done():
            handle = self.plan_future.result()
            self.plan_future = None
            if handle.accepted:
                self.plan_result = handle.get_result_async()
            else:
                self.loop_retry_at = now + 4.
        if self.plan_result is not None and self.plan_result.done():
            result = self.plan_result.result()
            self.plan_result = None
            if same_start and self.plan_revision == self.revision:
                path = result.result.path
                if result.status == GoalStatus.STATUS_SUCCEEDED and len(path.poses) >= 2:
                    self.planned = True
                    self.path.publish(path)
                    next_waypoint = self.loop_goals[self.loop_goal_start]
                    self.goal_pub.publish(self.path_from_poses([next_waypoint]).poses[0])
                    self.get_logger().info(
                        f'Nav2 melanjutkan dari waypoint {self.loop_goal_start + 2} '
                        f'({len(path.poses)} pose).')
                else:
                    self.loop_retry_at = now + 4.
                    self.get_logger().warning('Nav2 belum menemukan sambungan ke rute keliling.')

        if (current is not None and not self.planned and self.plan_future is None
                and self.plan_result is None and now >= self.loop_retry_at
                and self.loop_plan.server_is_ready()):
            index = next_loop_goal(self.loop, self.loop_goals, current)
            self.loop_waiting_alignment = index is None
            if index is None:
                return
            self.loop_goal_start = index
            self.loop_plan_start, self.plan_revision = current, self.revision
            start = self.path_from_poses([current]).poses[0]
            goals = self.path_from_poses(self.loop_goals[index:]).poses
            self.plan_future = self.loop_plan.send_goal_async(ComputePathThroughPoses.Goal(
                start=start, goals=goals, use_start=True, planner_id='GridBased'))

    def publish_loop_preview(self):
        path = self.path_from_poses(self.loop)
        self.path.publish(path)
        self.goal_pub.publish(path.poses[0])

    def start_cell(self, now):
        if self.gps_primary:
            if self.count_publishers('/navigation/localization_status') != 1:
                return 'WAITING_FOR_GPS_LOCALIZATION', None
            if self.localization_state != 'GPS_TRACKING':
                return self.localization_state, None
        elif self.drive and self.require_lidar_tracking:
            if self.count_publishers('/navigation/localization_status') != 1:
                return 'WAITING_FOR_POSE', None
            if self.localization_state != 'TRACKING':
                return self.localization_state, None
        if self.drive:
            if self.occupancy is None:
                return 'WAITING_FOR_MANUAL_V2', None
            if not self.static_map_ok or self.count_publishers('/map') != 1:
                return 'MANUAL_V2_MAP_MISMATCH', None
        if self.odom is None or now - self.odom >= .45:
            return 'WAITING_FOR_POSE', None
        if self.costmap is None or now - self.costmap[1] > 2.:
            return 'WAITING_FOR_COSTMAP', None
        grid = self.costmap[0]
        info = grid.metadata
        if (grid.header.frame_id != 'map' or not math.isfinite(info.resolution)
                or info.resolution <= 0. or len(grid.data) != info.size_x * info.size_y
                or not all(map(math.isfinite, (info.origin.position.x, info.origin.position.y)))):
            return 'INVALID_COSTMAP', None
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return 'WAITING_FOR_POSE', None
        if not self.fresh_stamp(transform.header.stamp, .45):
            return 'WAITING_FOR_POSE', None
        start = transform.transform.translation
        if not math.isfinite(start.x) or not math.isfinite(start.y):
            return 'WAITING_FOR_POSE', None
        y, x = costmap_cell(start.x, start.y, info.origin.position, info.resolution)
        if not (0 <= x < info.size_x and 0 <= y < info.size_y):
            return 'OUTSIDE_MAP', None
        index = y * info.size_x + x
        cost = grid.data[index]
        if self.drive:
            o = info.origin
            if not np.allclose([info.size_x, info.size_y, info.resolution, o.position.x, o.position.y],
                               self.static_geometry, rtol=0., atol=1e-6):
                return 'COSTMAP_GEOMETRY_MISMATCH', None
            static_cost = self.occupancy.data[index]
            if static_cost == -1:
                return 'MANUAL_V2_UNKNOWN', None
            if static_cost == 100:
                return 'MANUAL_V2_OCCUPIED', None
            if cost == 255:
                return 'MANUAL_V2_FREE_COSTMAP_NO_DATA', None
            if cost == 254:
                return 'MANUAL_V2_FREE_COSTMAP_OBSTACLE', None
            if cost == 253:
                return 'MANUAL_V2_FREE_COSTMAP_MARGIN', None
        if cost == 255:
            return 'UNKNOWN', None
        if cost >= 253:
            return 'BLOCKED', None
        return 'FREE', (y, x)

    def start_is_free(self, now):
        return self.start_cell(now)[0] == 'FREE'

    def publish_start_status(self):
        now = time.monotonic()
        status, _ = self.start_cell(now)
        if self.loop is not None and self.loop_complete:
            status = 'LOOP_DONE'
        elif self.loop is not None and status == 'FREE':
            if self.nav_handle is not None:
                status = 'LOOP_ACTIVE'
            elif self.planned:
                status = 'LOOP_READY'
            elif self.loop_waiting_alignment:
                status = 'LOOP_ALIGN_FORWARD'
            elif now < self.loop_retry_at:
                status = 'LOOP_NO_ROUTE'
            else:
                status = 'LOOP_PLANNING'
        elif self.recorded is not None and status == 'FREE' and self.nav_handle is None:
            if self.recorded_route_auto_join and self.recorded_route_done and self.post_route_goal is not None:
                status = 'SGLC_GOAL_ACTIVE' if self.nav_future is not None else 'SGLC_P3_READY'
            elif self.completed_goal_revision == self.revision:
                status = 'REPLAY_DONE'
            elif self.recorded_pose_is_clear(now, starting=True):
                if self.recorded_route_auto_join:
                    status = ('SGLC_INDOOR_READY' if self.recorded_controller_id == 'SglcIndoor'
                              else 'SGLC_START_READY')
                else:
                    status = ('REPLAY_APPROACH_READY' if self.joined_recorded is not None
                              else 'REPLAY_START_READY')
            elif self.recorded_auto_approach:
                status = ('REPLAY_APPROACH_NO_PATH' if now < self.recorded_approach_retry_at
                          else 'REPLAY_APPROACH_PLANNING')
            elif self.recorded_route_auto_join:
                status = 'SGLC_WAITING_ROUTE'
            else:
                status = 'REPLAY_WAITING_START'
        elif getattr(self, 'unified_goals', False) and status == 'FREE' and self.recorded is None:
            if self.completed_goal_revision == self.revision:
                status = 'NAV_DONE'
            elif self.nav_handle is not None:
                status = 'NAV_ACTIVE'
            elif self.planned:
                status = 'NAV_READY'
            elif self.requested_goal is not None:
                status = ('NAV_NO_PATH' if self.plan_revision == self.revision
                          and self.plan_future is None and self.plan_result is None else 'NAV_PLANNING')
        if status != self.last_start_status:
            self.start_status_pub.publish(String(data=status))
            self.get_logger().info(f'Nav2 start: {status}')
            self.last_start_status = status

    def publish_sglc_phase(self):
        """Report the known approach, ramp and P3 phases for the unified route."""
        if not self.recorded_route_auto_join:
            return
        phase = ('SGLC_IDLE' if self.sglc_goal_path is not None and self.recorded is None
                 else 'SGLC_WAITING_ROUTE')
        route = self.joined_recorded
        if getattr(self, 'sglc_stage', None) == 'arrival_blocked':
            phase = 'SGLC_ARAH_TERHALANG'
        elif getattr(self, 'sglc_stage', None) == 'arrival_turn':
            phase = 'SGLC_ATUR_ARAH'
        elif getattr(self, 'sglc_stage', None) == 'indoor_waiting':
            phase = 'SGLC_PILIH_TUJUAN'
        elif getattr(self, 'sglc_stage', None) == 'indoor_complete':
            phase = 'SGLC_SELESAI'
        elif getattr(self, 'sglc_stage', None) == 'indoor_goal' and self.nav_handle is None:
            phase = 'SGLC_TUJUAN_DIKONFIRMASI'
        elif self.recorded_controller_id == 'SglcIndoor' and self.recorded is not None:
            phase = 'SGLC_LORONG'
        elif self.sglc_mission_routes:
            if self.completed_goal_revision == self.revision:
                phase = 'SGLC_SELESAI'
            elif self.nav_handle is not None:
                phase = 'SGLC_GOAL_ACTIVE'
            elif self.planned:
                phase = 'SGLC_START_READY'
        elif route is not None:
            current = self.loop_start_pose()
            if current is not None:
                distances = np.linalg.norm(route[:, :2] - np.asarray(current[:2]), axis=1)
                index = int(distances.argmin())
                remaining = float(np.linalg.norm(np.diff(route[index:, :2], axis=0), axis=1).sum())
                if remaining <= .60:
                    phase = 'SGLC_P3'
                elif remaining <= 8.30:
                    phase = 'SGLC_TANJAKAN'
                else:
                    phase = 'SGLC_PENDEKATAN'
        if getattr(self, 'sglc_confirm_indoor', False) or phase != self.last_sglc_phase:
            self.sglc_phase_pub.publish(String(data=phase))
        if phase != self.last_sglc_phase:
            self.get_logger().info(f'Fase rute SGLC: {phase}')
            self.last_sglc_phase = phase

    def choose_entry(self):
        if (not len(self.preview_entries) or self.planned or
                (self.requested_goal is not None and not self.automatic_preview) or
                self.plan_future is not None or self.plan_result is not None or
                (self.automatic_preview and self.plan_revision != self.revision) or
                not self.can_plan_from_current_pose(time.monotonic())):
            return
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return
        q = tf.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        candidates = []
        for i, (x, y, heading) in enumerate(self.preview_entries):
            if i not in self.entries_tried:
                distance = math.hypot(x-tf.translation.x, y-tf.translation.y)
                angle = abs(math.remainder(heading-yaw, 2*math.pi))
                candidates.append((distance + 1.55*angle, i))
        if candidates:
            _, i = min(candidates)
            x, y, heading = self.preview_entries[i]
            goal = PoseStamped(header=Header(frame_id='map'))
            goal.pose.position.x, goal.pose.position.y = float(x), float(y)
            goal.pose.orientation.z = math.sin(heading/2)
            goal.pose.orientation.w = math.cos(heading/2)
            self.select(goal)
            self.entries_tried.add(i)
            self.automatic_preview = True
            self.get_logger().info(f'Pratinjau akses ke waypoint {i+1}')

    def retry_plan(self, reason):
        # Only retry path computation. Active motion belongs to the Nav2 tree.
        retries = 5 if self.unified_goals and self.recorded is None else 1
        if (self.drive and self.plan_revision == self.revision and not self.automatic_preview
                and self.nav_handle is None and self.nav_future is None
                and self.plan_retries < retries):
            self.plan_retries += 1
            delay = 1. if self.plan_retries == 1 else 2.
            self.plan_revision = None
            self.plan_retry_at = time.monotonic() + delay
            self.get_logger().info(
                f'{reason} Hitung ulang {self.plan_retries}/{retries} dalam {delay:g} s.')
        else:
            self.get_logger().warning(reason)

    def update_plan(self):
        self.choose_entry()
        if self.plan_future is not None and self.plan_future.done():
            self.plan_handle = self.plan_future.result()
            self.plan_future = None
            if self.plan_handle.accepted:
                self.plan_result = self.plan_handle.get_result_async()
            elif self.plan_revision == self.revision:
                self.retry_plan('Nav2 menolak permintaan rute.')
        if self.plan_result is not None and self.plan_result.done():
            result = self.plan_result.result()
            self.plan_handle = self.plan_result = None
            if self.plan_revision == self.revision:
                if not self.can_plan_from_current_pose(time.monotonic()):
                    self.plan_revision = None
                elif result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
                    self.planned = True
                    self.path.publish(result.result.path)
                    self.goal_pub.publish(self.goal)
                    self.get_logger().info('Nav2 planned %d poses' % len(result.result.path.poses))
                    if self.allow_auto_reverse:
                        self.get_logger().info(
                            f'Segmen mundur pada rute RViz: {count_reverse_segments(result.result.path)}')
                else:
                    self.retry_plan('Nav2 belum menemukan jalur bebas.')
        if (self.requested_goal is not None and self.occupancy is not None
                and time.monotonic() >= self.plan_retry_at
                and self.odom is not None
                and time.monotonic() - self.odom < .45
                and self.plan_revision != self.revision and self.plan_future is None
                and self.plan_result is None and self.plan.server_is_ready()):
            status, cell = self.start_cell(time.monotonic())
            if status != 'FREE':
                self.get_logger().warning(f'Nav2 belum bisa merencanakan dari pose ini ({status}).',
                                          throttle_duration_sec=5.)
                return
            grid = self.costmap[0]
            info = grid.metadata
            occupancy = self.occupancy
            raw = occupancy.info
            origin = info.origin.position
            if (occupancy.header.frame_id != 'map'
                    or (raw.width, raw.height) != (info.size_x, info.size_y)
                    or len(occupancy.data) != len(grid.data)
                    or not math.isclose(raw.resolution, info.resolution, abs_tol=1e-7)
                    or not math.hypot(raw.origin.position.x - origin.x,
                                      raw.origin.position.y - origin.y) <= 1e-6):
                self.get_logger().warning('Waiting for the occupancy map to match the global costmap.',
                                          throttle_duration_sec=5.)
                return
            self.plan_revision = self.revision
            shape = (info.size_y, info.size_x)
            costs = np.asarray(grid.data).reshape(shape)
            measured = np.asarray(occupancy.data).reshape(shape)
            p = self.requested_goal.pose.position
            clicked = (p.x, p.y)
            target = nearby_goal(costs, measured, origin, info.resolution,
                                 cell, clicked, self.goal_snap_radius)
            if target is None:
                self.retry_plan('Belum ada sel tujuan yang dapat dijangkau.')
                return
            self.goal = deepcopy(self.requested_goal)
            self.goal.pose.position.x, self.goal.pose.position.y = target
            self.goal.header.stamp = self.get_clock().now().to_msg()
            if target != clicked:
                self.get_logger().info('Goal snapped (%.2f, %.2f) -> (%.2f, %.2f)' %
                                       (*clicked, *target))
            self.plan_future = self.plan.send_goal_async(
                ComputePathToPose.Goal(goal=self.goal, planner_id='GridBased'))

    def arrival_turn(self):
        current = self.loop_start_pose()
        x, y, yaw = self.indoor_arrival
        if current is None or math.dist(current[:2], (x, y)) > .50:
            return None
        delta = wrapped(yaw - current[2])
        if abs(delta) <= .22:
            return 0.
        turn = np.array([current, (*current[:2], yaw)])
        if not swept_path_is_free(self.recorded_grid, self.recorded_geometry,
                                  self.recorded_bounds, turn, spacing=.025):
            return None
        return float(delta)

    def update_navigation(self, healthy, now):
        route_auto_join = getattr(self, 'recorded_route_auto_join', False)
        route_done = getattr(self, 'recorded_route_done', False)
        sglc_stage = getattr(self, 'sglc_stage', 'route')
        post_goal = getattr(self, 'post_route_goal', None)
        post_goal_navigate = getattr(self, 'post_goal_navigate', None)
        if self.nav_future is not None and self.nav_future.done():
            handle = self.nav_future.result()
            self.nav_future = None
            if handle.accepted:
                self.nav_result = handle.get_result_async()
                if healthy and self.nav_revision == self.revision and not self.nav_cancel_pending:
                    self.nav_handle = handle
                else:
                    handle.cancel_goal_async()
        if self.nav_result is not None and self.nav_result.done():
            succeeded = self.nav_result.result().status == GoalStatus.STATUS_SUCCEEDED
            if self.loop is not None and self.nav_handle is not None:
                self.loop_complete = succeeded
                if self.loop_complete:
                    self.get_logger().info('Satu putaran Teknik selesai.')
            elif self.loop is None and succeeded and self.nav_revision == self.revision:
                if (getattr(self, 'indoor_arrival', None) is not None
                        and (sglc_stage in ('indoor_goal', 'suffix', 'arrival_turn')
                             or (sglc_stage == 'route' and self.sglc_spin_yaw is None))):
                    self.recorded_route_done = True
                    self.velocity = None
                    turn = self.arrival_turn() if healthy and self.nav_handle is not None else None
                    if turn == 0.:
                        self.sglc_stage = 'indoor_complete'
                        self.completed_goal_revision = self.revision
                        self.used = True
                    elif turn is None or sglc_stage == 'arrival_turn':
                        self.sglc_stage = 'arrival_blocked'
                        self.planned = False
                        self.used = True
                        self.clear_preview_path()
                        self.get_logger().warning('Arah akhir SGLC belum tercapai. Periksa ruang putar dan pose.')
                    else:
                        self.sglc_stage = 'arrival_turn'
                        self.used = False
                elif (route_auto_join and self.recorded is not None and sglc_stage == 'route'
                        and getattr(self, 'sglc_spin_yaw', None) is not None):
                    # The first FollowPath action ends at the free landing.  A
                    # separate Spin action is safer than asking DWB to drive
                    # the point-robot hairpin with the full chair footprint.
                    self.recorded_route_done = route_done = True
                    self.sglc_stage = 'spin'
                    self.used = False
                    self.get_logger().info(
                        'Landing SGLC tercapai. Nav2 melakukan spin aman sebelum ruas lorong.')
                elif (route_auto_join and self.recorded is not None and sglc_stage == 'spin'):
                    index = getattr(self, 'sglc_selected_route_index', 0)
                    suffixes = getattr(self, 'sglc_action_suffixes', ())
                    suffix = suffixes[index][0] if index < len(suffixes) else None
                    if suffix is not None:
                        self.recorded = suffix
                        self.joined_recorded = None
                        self.recorded_route_done = route_done = False
                        self.sglc_stage = 'suffix'
                        self.sglc_spin_yaw = None
                        self.planned = True
                        self.path.publish(self.path_from_poses(suffix))
                        self.get_logger().info(
                            'Spin selesai. DWB melanjutkan ruas tanjakan dan lorong SGLC.')
                    else:
                        self.sglc_stage = 'done'
                        self.completed_goal_revision = self.revision
                        self.used = True
                elif (route_auto_join and self.sglc_mission_routes
                      and sglc_stage == 'suffix'):
                    # A full SGLC mission already ends at the requested indoor
                    # pose.  Do not fall through to the legacy "drive to a
                    # post-route RViz goal" branch: that branch owns a
                    # NavigateToPose target and is not part of this mission.
                    self.sglc_stage = 'done'
                    self.completed_goal_revision = self.revision
                    self.used = True
                    self.get_logger().info('Goal lorong SGLC tercapai (2 m di dalam).')
                elif (route_auto_join and self.recorded is not None and not route_done
                      and post_goal is not None):
                    self.recorded_route_done = route_done = True
                    self.recorded_controller_id = 'SglcIndoor'
                    self.used = False
                    self.get_logger().info('P3 tercapai. Nav2 melanjutkan ke goal RViz yang dipilih.')
                else:
                    self.completed_goal_revision = self.revision
                    self.used = True
                    if getattr(self, 'sglc_mission_routes', ()):
                        self.get_logger().info('Goal lorong SGLC tercapai.')
                if ((getattr(self, 'unified_goals', False) and sglc_stage == 'indoor_goal'
                     or getattr(self, 'sglc_confirm_indoor', False))
                        and self.nav_handle is not None
                        and self.completed_goal_revision == self.revision):
                    if sglc_stage == 'indoor_goal':
                        self.sglc_stage = 'indoor_complete'
                    elif getattr(self, 'sglc_mission_routes', ()):
                        self.sglc_stage = 'indoor_waiting'
                        self.get_logger().info('Titik masuk SGLC tercapai. Menunggu konfirmasi tujuan RViz.')
            elif sglc_stage == 'arrival_turn' and self.nav_revision == self.revision:
                self.sglc_stage = 'arrival_blocked'
                self.planned = False
                self.used = True
                self.clear_preview_path()
            self.nav_handle = self.nav_result = None
        # A result callback can advance the SGLC state machine (route -> spin
        # -> suffix).  Refresh the local snapshot before deciding which action
        # to send; otherwise the stale stage re-sends the prefix or constructs
        # an unrelated NavigateToPose request.
        route_done = getattr(self, 'recorded_route_done', route_done)
        sglc_stage = getattr(self, 'sglc_stage', sglc_stage)
        post_goal = getattr(self, 'post_route_goal', post_goal)
        if not healthy:
            self.cancel()
        else:
            client = self.navigate
            if sglc_stage in ('spin', 'arrival_turn'):
                client = getattr(self, 'spin', self.navigate)
            elif route_done and post_goal is not None:
                client = post_goal_navigate
            elif self.recorded is not None:
                client = getattr(self, 'recorded_navigate', None) or self.navigate
            if (not self.used and self.planned and self.nav_future is None
                    and self.nav_result is None and client.server_is_ready()):
                self.nav_revision, self.nav_started, self.used = self.revision, now, True
                self.nav_cancel_pending = False
                self.velocity = None
                self.last_navigation_velocity = None
                if self.loop is not None:
                    goals = self.path_from_poses(self.loop_goals[self.loop_goal_start:]).poses
                    request = NavigateThroughPoses.Goal(poses=goals)
                elif sglc_stage == 'arrival_turn':
                    delta = self.arrival_turn()
                    if delta is None:
                        self.sglc_stage = 'arrival_blocked'
                        self.planned = False
                        self.clear_preview_path()
                        return False
                    if delta == 0.:
                        self.sglc_stage = 'indoor_complete'
                        self.completed_goal_revision = self.revision
                        return False
                    request = Spin.Goal(target_yaw=delta, time_allowance=Duration(sec=10))
                elif sglc_stage == 'spin':
                    request = Spin.Goal(
                        target_yaw=float(self.sglc_spin_yaw),
                        time_allowance=Duration(sec=10, nanosec=0),
                    )
                elif self.recorded is not None and not route_done:
                    route = self.recorded if self.joined_recorded is None else self.joined_recorded
                    checker = ('sglc_landing' if sglc_stage == 'route'
                               and getattr(self, 'sglc_spin_yaw', None) is not None
                               else 'goal_checker')
                    request = FollowPath.Goal(path=self.path_from_poses(route),
                                              controller_id=getattr(self, 'recorded_controller_id', 'FollowPath'),
                                              goal_checker_id=checker)
                elif route_done and post_goal is not None:
                    post_goal.header.stamp = self.get_clock().now().to_msg()
                    request = NavigateToPose.Goal(pose=post_goal)
                else:
                    request = NavigateToPose.Goal(pose=self.goal)
                self.nav_future = client.send_goal_async(request)
        # Keep AUTO neutral while Nav2 accepts the terminal spin. Never reuse
        # the last FollowPath velocity during the action handover.
        if (healthy and sglc_stage == 'arrival_turn' and self.nav_future is not None
                and not self.nav_cancel_pending and now - self.nav_started < 1.):
            self.velocity = None
            return True
        if self.nav_handle is not None:
            if self.velocity is not None and now - self.velocity[2] < CHECKED_VELOCITY_MAX_AGE_S:
                self.last_navigation_velocity = self.velocity[2]
                return True
            if (getattr(self, 'reverse_recovery', False) and self.nav_revision == self.revision
                    and (self.recorded is None or (route_done and post_goal is not None))
                    and self.count_publishers('/navigation/collision_checked') == 1):
                last = self.last_navigation_velocity
                if now - (self.nav_started if last is None else last) <= REVERSE_RECOVERY_NEUTRAL_S:
                    # Keep the joystick's AUTO authorization alive with a neutral demand.
                    # A stale velocity is never replayed.
                    self.velocity = None
                    return True
            if now - self.nav_started > 1.:
                self.cancel()
        return False

    def hold_for_pose(self, now, allow_hold, status):
        started = self.pose_pause_since
        waiting = status in ('WAITING_FOR_POSE', LIDAR_WAIT_STATUS)
        if started is None and not waiting:
            return False
        allowed = (allow_hold and not self.gps_primary
                   and self.localization_state in ('TRACKING', LIDAR_WAIT_STATUS)
                   and self.nav_handle is not None and self.nav_revision == self.revision
                   and self.nav_result is not None and not self.nav_result.done()
                   and self.count_publishers('/navigation/localization_status') == 1
                   and self.static_map_ok and self.count_publishers('/map') == 1)
        if allowed and status == LIDAR_WAIT_STATUS:
            self.pose_pause_timeout_s = LIDAR_UPDATE_WAIT_S
        if not allowed or (started is not None and (
                now - started >= self.pose_pause_timeout_s or not (waiting or status == 'FREE'))):
            if started is not None:
                self.get_logger().warning('AUTO dibatalkan. Pose atau kendali belum pulih selama jeda netral.')
                self.cancel()
            return False
        if waiting:
            if started is None:
                if status != LIDAR_WAIT_STATUS and (
                        self.velocity is None or now - self.velocity[2] >= .18):
                    return False
                self.pose_pause_since = now
                self.get_logger().info('AUTO netral sementara menunggu pembaruan pose LiDAR.')
            self.velocity = None
            return True
        if (self.velocity is not None and self.odom is not None
                and self.odom <= self.velocity[2] <= now and now - self.velocity[2] < .18):
            self.pose_pause_since = None
            self.pose_pause_timeout_s = POSE_PAUSE_S
            return False
        return True

    def publish_demand(self, forward, turn):
        total = max(1., (abs(forward) + abs(turn)) / .5)
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = forward / total, turn / total
        self.demand.publish(msg)

    def tick(self):
        now = time.monotonic()
        if self.drive and (self.nav_handle is not None or self.pose_pause_since is not None):
            requested = self.request_time is not None and now - self.request_time < .2
            cloud_fresh = self.cloud is not None and now - self.cloud < .35
            start_status, _ = self.start_cell(now)
            if self.hold_for_pose(now, requested and cloud_fresh, start_status):
                self.publish_demand(0., 0.)
                self.ready.publish(Bool(data=True))
                return
        if self.loop is not None:
            self.update_loop_preview(now)
        elif self.recorded is None and getattr(self, 'sglc_stage', None) != 'indoor_waiting':
            if self.planned and not self.can_plan_from_current_pose(now):
                self.clear_preview_path()
                self.planned, self.plan_revision = False, None
            self.update_plan()
        elif self.recorded is not None:
            if not self.recorded_route_done:
                self.update_recorded_preview(now)
        if not self.drive:
            return
        now = time.monotonic()
        requested = self.request_time is not None and now - self.request_time < .2
        cloud_fresh = self.cloud is not None and now - self.cloud < .35
        start_status, _ = self.start_cell(now)
        healthy = requested and cloud_fresh and start_status == 'FREE'
        if requested and (self.nav_handle is not None or self.nav_future is not None):
            if start_status != 'FREE':
                self.get_logger().warning(f'AUTO mencabut perintah pada posisi kursi ({start_status}).',
                                          throttle_duration_sec=2.)
            elif not cloud_fresh:
                self.get_logger().warning('AUTO mencabut perintah karena data LiDAR tidak segar.',
                                          throttle_duration_sec=2.)
        if (healthy and self.recorded is not None
                and not self.recorded_route_done
                and not (getattr(self, 'sglc_stage', 'route') == 'route'
                         and getattr(self, 'sglc_spin_yaw', None) is not None)):
            healthy = self.recorded_pose_is_clear(now, starting=self.nav_handle is None)
            if not healthy and (self.nav_handle is not None or self.nav_future is not None):
                self.get_logger().warning(
                    'AUTO menghentikan FollowPath karena pose atau jalur rekaman gagal diperiksa.',
                    throttle_duration_sec=2.)
        if healthy and self.loop is not None and self.nav_future is None and self.nav_result is None:
            healthy = self.planned and not self.loop_complete
        active = self.update_navigation(healthy, now)
        self.ready.publish(Bool(data=active))
        if active:
            if self.velocity is None:
                self.publish_demand(0., 0.)
                return
            linear, angular, _ = self.velocity
            # The wheelchair bridge has a measured forward deadband.  During
            # the short, footprint-checked landing approach DWB may request a
            # sub-deadband crawl as it closes on the pivot; sending that as
            # zero makes the chair stop 20--30 cm early.  Hold the calibrated
            # minimum only for this audited segment, then let the normal
            # deadband behavior apply to every other route.
            if (0. < linear < self.curves['forward'][0, 0]
                    and getattr(self, 'sglc_stage', 'route') == 'route'
                    and getattr(self, 'sglc_spin_yaw', None) is not None):
                linear = float(self.curves['forward'][0, 0])
            if linear >= 0.:
                forward = self.normalized('forward', linear)
            else:
                forward = -self.normalized('reverse', abs(linear))
                if forward < 0.:
                    self.get_logger().info(
                        f'AUTO mengirim perintah mundur ({linear:.3f} m/s sebelum kalibrasi).',
                        throttle_duration_sec=2.)
            if linear != 0. and forward == 0.:
                self.get_logger().info(
                    f'Kecepatan {linear:.3f} m/s di bawah kalibrasi; kanal maju/mundur netral.',
                    throttle_duration_sec=2.)
            self.publish_demand(forward, self.normalized_turn(linear, angular))

    def normalized_turn(self, linear, angular):
        if angular == 0.:
            return 0.
        direction = 'left' if angular > 0. else 'right'
        # Classify the checked Twist before the longitudinal DAC deadband.
        name = f'spin_{direction}' if linear == 0. else direction
        return math.copysign(self.normalized(name, abs(angular)), angular)

    def can_plan_from_current_pose(self, now):
        return self.start_is_free(now)

    def validate_turn_limit(self, parameters):
        for parameter in parameters:
            if (parameter.name == 'turn_limit_rad_s'
                    and not (isinstance(parameter.value, float)
                             and 0. < parameter.value <= self.configured_turn_limit_rad_s)):
                return SetParametersResult(
                    successful=False,
                    reason=f'turn_limit_rad_s must be greater than 0 and at most '
                           f'{self.configured_turn_limit_rad_s:g} rad/s',
                )
        return SetParametersResult(successful=True)

    def normalized(self, name, speed):
        samples = self.curves[name]
        if name == 'forward':
            limit = self.forward_limit_mps
        elif name == 'reverse':
            limit = self.reverse_limit_mps
        else:
            limit = self.get_parameter('turn_limit_rad_s').value
        return float(np.interp(min(speed, limit), samples[:, 0], samples[:, 1], left=0.))


def main():
    rclpy.init()
    node = NavigationGoal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.ready.publish(Bool(data=False))
            node.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
