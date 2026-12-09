"""The navigator node: turns GNSS, odometry, IMU and LiDAR into /cmd_vel along the survey lines.

Subscribes: gps/fix, gps/vel, imu/data, imu/heading_kalman, imu/heading/mag, odom, scan, emergency_stop,
survey_mode, reset_heading.
Publishes: cmd_vel, estimated_pose, survey_status (JSON for the dashboard), survey_path, survey_lines,
driven_route, obstacle_points, and the map -> base_link transform.

A mission is a list of steps: ('drive', start, end) along a survey line, ('headland', start, end) on a
turn or the run past a line end, and ('turn', angle) for a spot turn. control_step() runs at 20 Hz.
"""
import json
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, LaserScan, NavSatFix, NavSatStatus, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool, Empty, Float64, Header, String
from tf2_ros import TransformBroadcaster

from .detour import lateral_offset, nearest_group, plan_detour
from .geodesy import LocalTangentPlane, wrap_to_pi
from .imu_heading import ImuHeadingAligner
from .obstacle_monitor import line_frame, scan_points, to_world
from .pose_estimator import PoseEstimator
from .survey_grid import generate_survey_mission, survey_lines

# Every ROS parameter with its default; config/survey.yaml and the site files override these
PARAMETERS = [
    # Survey grid: GNSS position of line 1's start, direction of line 1 (rad from east), size (m)
    ('origin_latitude', -37.7963), ('origin_longitude', 144.9614), ('grid_bearing', 0.0),
    ('grid_width', 50.0), ('grid_length', 50.0), ('line_spacing', 5.0),
    # Driving: speed (m/s), turn rate limit (rad/s), braking (m/s^2), pure-pursuit lookahead (m)
    ('cruise_speed', 1.5), ('max_angular_velocity', 1.5),
    ('max_deceleration', 6.9), ('heading_gain', 1.5), ('lookahead_distance', 1.5),
    # When a run counts as finished, when the rover counts as stopped, and when it counts as lost
    ('arrival_tolerance', 0.05), ('halt_speed', 0.05), ('path_deviation_limit', 3.0),
    # Below halt_speed and this yaw rate (rad/s) the rover is standing and the estimator holds its heading
    ('standing_yaw_rate', 0.02),
    # Control loop period (s), wait after launch (s), uncertainty of the starting heading (rad)
    ('control_period', 0.05), ('startup_delay', 5.0), ('initial_heading_noise', 0.35),
    # Spot turns: rate limit, damping on the yaw rate, and the tolerances that end the turn
    ('rotation_rate', 1.0), ('rotation_damping', 0.6), ('rotation_tolerance', 0.04),
    ('rotation_settled_rate', 0.05),
    # Obstacles: stop distance, margins around an object, and extra margin before a hold releases
    ('obstacle_standoff', 0.5), ('obstacle_hysteresis', 0.1), ('obstacle_clearance', 0.15),
    ('hold_hysteresis', 0.5),
    # Rover and LiDAR geometry (m, rad); lidar_yaw is pi when the LiDAR is mounted facing backwards
    ('rover_half_width', 0.35), ('lidar_offset', 0.34),
    ('lidar_height', 0.395), ('lidar_yaw', 0.0), ('detection_field_of_view', 1.047), ('obstacle_range', 10.0),
    # Telling obstacles from ground: minimum height, range jump between objects, widest object angle
    ('minimum_obstacle_height', 0.15),
    ('range_step_threshold', 0.3), ('maximum_object_angle', 1.57),
    # Detours: how far ahead to plan, sideways acceleration allowed, length of each path segment
    ('detour_lookahead', 10.0), ('detour_lateral_acceleration', 1.0),
    ('detour_segment_length', 1.0),
    # Pose estimator (EKF) noise settings
    ('position_process_noise', 0.01), ('yaw_process_noise', 0.01),
    ('gnss_noise', 0.02), ('course_noise', 0.2), ('minimum_course_speed', 0.3),
    # gnss_offset: antenna position ahead of the rover centre (m); dead_reckoning: no IMU, use chassis yaw rate
    ('gnss_offset', -0.30), ('dead_reckoning', False), ('anchor_to_origin', False),
    # towed_length > 0 means the Tx and Rx carts are attached; start_mode: idle waits for Start on the dashboard
    ('towed_length', 0.0), ('start_mode', 'autonomous'), ('wait_at_line_start', False),
    # wait_mid_turn: stop halfway round every turn between lines (instead of at the next line's start) until Start
    ('wait_mid_turn', False),
    # The IMU yaw rate counts as lost after imu_timeout s; the chassis yaw rate stands in until it is back
    ('imu_timeout', 0.5),
    # IMU that does not turn with the rover (loose, on the bench): the chassis turning faster than imu_check_rate
    # (rad/s) while the IMU reads under imu_still_rate for imu_check_time s stops it being trusted for the yaw
    # rate, until it turns again with the chassis
    ('imu_check_rate', 0.2), ('imu_still_rate', 0.05), ('imu_check_time', 1.0),
    # Test lines from the dashboard are saved per site file and used again at the next start with that site
    ('plan_file', '~/.config/tem-rover/test_lines.json'), ('site_file', ''),
    # turn_radius 0 = spot turns, > 0 = driven U-turns; headland = extra run past each line end (m)
    ('turn_radius', 0.0), ('headland', 0.0), ('turn_segment_length', 0.5),
    # Driven route for the dashboard: spacing between stored points (m) and publish period (s)
    ('route_spacing', 0.25), ('route_period', 2.0),
    # IMU Kalman heading (imu_processing heading_live) as an EKF measurement. mode: disabled, learn (offset to the
    # map from GNSS course on straight driving) or fixed (imu_heading_offset); map heading = IMU heading + offset
    ('imu_heading_mode', 'learn'), ('imu_heading_offset', 0.0),
    # Measurement noise (rad), rejection gate (standard deviations), course samples to learn the offset from,
    # largest yaw rate (rad/s) a learning sample is taken at, and age (s) after which a heading is ignored
    ('imu_heading_noise', 0.1), ('imu_heading_gate', 3.0), ('imu_offset_samples', 20),
    ('imu_learning_yaw_rate', 0.1), ('imu_heading_timeout', 0.5),
    # Turn check before use: yaw rate that counts as turning (rad/s), smallest turn judged (rad), largest
    # allowed difference between IMU and EKF turn (rad); rejections in a row before a learned offset is dropped
    ('imu_turn_rate', 0.2), ('imu_minimum_turn', 0.5), ('imu_turn_tolerance', 0.26), ('imu_rejection_limit', 40),
]

# States in which the rover must stand still
HALTED_STATES = ('WAITING_FOR_FIX', 'STOPPED', 'COMPLETE', 'LOST', 'HOLDING')


def roll_pitch(orientation):
    """Roll and pitch from a quaternion, ignoring yaw."""
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    return np.array([roll, pitch])


def path_message(points):
    """A map-frame Path through the given points."""
    message = Path()
    message.header.frame_id = 'map'
    for point in points:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = float(point[0]), float(point[1])
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


# The settings a Test lines plan changes
PLAN_SETTINGS = ('grid_width', 'grid_length', 'line_spacing', 'headland')


class SurveyNavigator(Node):
    """The only node that publishes /cmd_vel: follows the mission step by step."""

    def __init__(self, **node_options):
        super().__init__('survey_navigator', **node_options)
        for name, default in PARAMETERS:
            self.declare_parameter(name, default)
        self.settings = {name: self.get_parameter(name).value for name, _ in PARAMETERS}

        self.tangent_plane = LocalTangentPlane(self.settings['origin_latitude'],
                                               self.settings['origin_longitude'])
        self.mission = []
        self.estimator = PoseEstimator(self.settings['position_process_noise'],
                                       self.settings['yaw_process_noise'], self.settings['gnss_noise'],
                                       self.settings['course_noise'],
                                       self.settings['minimum_course_speed'],
                                       self.settings['gnss_offset'], self.settings['initial_heading_noise'])

        # Index of the mission step being driven
        self.step_index = 0
        # The line whose start the rover last stopped at for the operator
        self.waited_line = 1
        # First step of the turn the rover last stopped halfway round (wait_mid_turn)
        self.waited_turn = None
        # Set by the first Start of a layout: before it, moving the rover is not recorded as the driven route
        self.survey_started = False
        # Last IMU message and the chassis yaw rate that stands in without it
        self.imu_at = None
        self.chassis_yaw_rate = 0.0
        self.imu_lost_logged = False
        # Latest IMU yaw rate, whether it is trusted, and since when it has disagreed with the chassis
        self.imu_yaw_rate = 0.0
        self.imu_trusted = True
        self.imu_disagree_since = None
        self.commanded_speed = 0.0
        # Speed and yaw rate as measured by the chassis or the IMU
        self.measured_speed = 0.0
        self.yaw_rate = 0.0
        # Roll and pitch from the IMU, used to tell ground returns from obstacles
        self.attitude = np.zeros(2)
        # Latest IMU Kalman and magnetometer headings (rad, IMU frame) with their arrival times
        self.imu_heading = None
        self.imu_heading_at = None
        self.mag_heading = None
        # Offset of the IMU heading to the map, and whether the EKF may use it yet
        self.imu_aligner = self.new_imu_aligner()
        # Last EKF heading innovation from the IMU (rad) and how many were rejected by the gate
        self.imu_innovation = None
        self.imu_rejected = 0
        # Obstacle points from the latest scan, in map coordinates
        self.obstacle_points = np.empty((0, 2))
        # Start and end of the survey line being driven, kept while a detour replaces its steps
        self.survey_line = None
        # Sideways shift of the current detour; its sign is the side already chosen
        self.detour_offset = 0.0
        self.emergency_stop = False
        self.has_fix = False
        # state: what the rover is doing; mode: what the operator allows (idle, autonomous, manual)
        self.state = 'WAITING_FOR_FIX'
        self.mode = self.settings['start_mode']
        # Heading a spot turn is aiming for
        self.turn_target = None
        self.started_at = None

        # Outputs: drive command, pose, dashboard status, obstacles, and latched paths
        self.command_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pose_publisher = self.create_publisher(PoseStamped, 'estimated_pose', 10)
        self.status_publisher = self.create_publisher(String, 'survey_status', 10)
        self.obstacle_publisher = self.create_publisher(PointCloud2, 'obstacle_points', 10)
        self.route_publisher = self.create_publisher(
            Path, 'driven_route', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.route = []
        self.create_timer(self.settings['route_period'], self.publish_route)
        self.transform_broadcaster = TransformBroadcaster(self)
        self.path_publisher = self.create_publisher(
            Path, 'survey_path', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.lines_publisher = self.create_publisher(
            Path, 'survey_lines', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Inputs: GNSS position and velocity, IMU, chassis odometry, LiDAR, and the dashboard buttons
        self.create_subscription(NavSatFix, 'gps/fix', self.on_fix, 10)
        # East and north antenna velocity from the receiver's RMC/VTG course and speed
        self.create_subscription(TwistStamped, 'gps/vel', self.on_velocity, 10)
        self.create_subscription(Imu, 'imu/data', self.on_imu, 10)
        if self.settings['imu_heading_mode'] != 'disabled':
            self.create_subscription(Float64, 'imu/heading_kalman', self.on_imu_heading, 10)
            self.create_subscription(Float64, 'imu/heading/mag', self.on_mag_heading, 10)
        # dead_reckoning: no IMU, so the chassis feedback supplies the yaw rate; GNSS is still required
        self.create_subscription(Odometry, 'odom', self.on_chassis_odometry
                                 if self.settings['dead_reckoning'] else self.on_odometry, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(Bool, 'emergency_stop', self.on_emergency_stop, 10)
        self.create_subscription(String, 'survey_mode', self.on_mode, 10)
        # Dashboard "Reset orientation": the present orientation becomes the heading reference again
        self.create_subscription(Empty, 'reset_heading', self.on_reset_heading, 10)
        # Dashboard "Test lines": a new number of lines, length, spacing, side and headland, while not surveying
        self.create_subscription(String, 'survey_plan', self.on_plan, 10)
        # The site file's own layout (Back to the site lines), then any test lines saved for this site
        self.site_layout = {name: self.settings[name] for name in PLAN_SETTINGS}
        saved = self.saved_plans().get(self.settings['site_file'])
        if saved and self.settings['site_file']:
            self.settings.update(saved['settings'])
            self.get_logger().info(f'Test lines saved for this site: {self.plan_text()}')
        # A grid anchored on the site corner needs no position: lay it out now, so the dashboard shows it
        # before the first fix (and in preview mode, which has no GNSS)
        if self.settings['anchor_to_origin']:
            bearing = self.settings['grid_bearing']
            self.grid = (bearing, np.zeros(2))
            self.mission = self.mission_for(bearing, np.zeros(2))
            self.publish_path()
        self.create_timer(self.settings['control_period'], self.control_step)

        self.get_logger().info('Waiting for a GNSS fix; the rover must face along line 1')

    def publish_pose(self):
        """Publishes the estimated pose and the same pose as the map -> base_link transform."""
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.pose.position.x, message.pose.position.y = map(float, self.estimator.position)
        message.pose.orientation.z = float(np.sin(self.estimator.heading / 2.0))
        message.pose.orientation.w = float(np.cos(self.estimator.heading / 2.0))
        self.pose_publisher.publish(message)

        transform = TransformStamped()
        transform.header, transform.child_frame_id = message.header, 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = map(float, self.estimator.position)
        transform.transform.rotation = message.pose.orientation
        self.transform_broadcaster.sendTransform(transform)

    def publish_route(self):
        """The whole driven route, latched, so a page opened mid-survey still shows it."""
        message = path_message(self.route)
        message.header.stamp = self.get_clock().now().to_msg()
        self.route_publisher.publish(message)

    def record_route(self):
        """Stores the position once the rover has moved route_spacing since the last stored point."""
        if not self.survey_started:                   # moving the rover before Start is not part of the route
            return
        position = self.estimator.position
        if not self.route or np.hypot(*(position - self.route[-1])) > self.settings['route_spacing']:
            self.route.append(tuple(map(float, position)))

    def publish_status(self):
        """One JSON line per control step for the operator dashboard."""
        cross_track = 0.0
        if self.survey_line is not None:
            cross_track = line_frame(self.estimator.position[None, :], *self.survey_line)[1][0]
        self.status_publisher.publish(String(data=json.dumps({
            'state': self.state, 'mode': self.mode, 'emergency_stop': self.emergency_stop,
            'x': float(self.estimator.position[0]), 'y': float(self.estimator.position[1]),
            'yaw_rate': float(self.yaw_rate), 'fix': self.has_fix,
            'extent': [self.settings['grid_width'], self.settings['grid_length']],
            'corridor': self.settings['rover_half_width'] + self.settings['obstacle_clearance'],
            'towed_length': self.settings['towed_length'],
            'lidar_yaw': self.settings['lidar_yaw'],
            'goal': self.goal(),
            # For the dashboard's predicted position (where the rover will be in a few seconds)
            'lookahead': self.steering_target(), 'measured_speed': float(self.measured_speed),
            'line': self.current_line(),
            'waiting_at_line_start': self.mode == 'idle' and self.waited_line == self.current_line() > 1,
            'started': self.survey_started, 'plan': self.plan(), 'imu_fresh': self.imu_fresh(),
            'yaw_source': 'imu' if self.imu_fresh() and self.imu_trusted else 'chassis',
            'imu_trusted': self.imu_trusted,
            'waiting_mid_turn': self.mode == 'idle' and self.waited_turn is not None
            and self.waited_turn == self.turn_first_step(),
            'lines': len(self.line_starts()),
            'speed': self.commanded_speed, 'heading': float(np.degrees(self.estimator.heading)),
            'cross_track': float(cross_track), 'detour': float(self.detour_offset),
            'obstacles': int(len(self.obstacle_points)),
            'blocked_in': float(min(self.blocking_distance(), 99.0)) if self.survey_line is not None else 99.0,
            # Heading estimation, for the dashboard plot and for tuning the EKF from recorded bags (degrees)
            'heading_std': float(np.degrees(np.sqrt(self.estimator.heading_variance))),
            'imu_live': self.imu_heading_fresh(), 'imu_stage': self.imu_aligner.stage,
            'imu_heading': self.in_map_degrees(self.imu_heading),
            'mag_heading': self.in_map_degrees(self.mag_heading),
            'imu_offset': None if self.imu_aligner.offset is None else float(np.degrees(self.imu_aligner.offset)),
            'imu_offset_progress': self.imu_aligner.progress,
            'imu_innovation': None if self.imu_innovation is None else float(np.degrees(self.imu_innovation)),
            'imu_rejected': self.imu_rejected,
        })))

    def in_map_degrees(self, imu_heading):
        """An IMU-frame heading in degrees anticlockwise from east, or None while it or the offset is unknown."""
        heading = self.imu_aligner.to_map(imu_heading)
        return None if heading is None else float(np.degrees(heading))

    def current_line(self):
        """Number of the survey line being driven, counting from 1."""
        return max(1, sum(start <= self.step_index for start in self.line_starts()))

    def grid_survey_lines(self):
        """Start and end of every survey line as surveyed, in map coordinates."""
        return survey_lines(self.settings['grid_width'], self.settings['grid_length'],
                            self.settings['line_spacing'], *self.grid)

    def line_start_ahead(self):
        """Distance to the start of this survey line while the operator still has to start it there, else None.

        Line 1 waits for Start before the rover moves at all; every later line waits at its start after the turn.
        """
        line = self.current_line()
        # With wait_mid_turn the operator's stop is halfway round the turn instead
        if self.settings['wait_mid_turn'] or not self.settings['wait_at_line_start'] or self.state != 'SURVEYING' \
                or line == self.waited_line:
            return None
        start, end = self.grid_survey_lines()[line - 1]
        return -float(line_frame(self.estimator.position[None, :], start, end)[0][0])

    def turn_first_step(self):
        """First step of the turn (headland run) being driven, or None off a turn."""
        if self.step_index >= len(self.mission) or self.mission[self.step_index][0] != 'headland':
            return None
        first = self.step_index
        while first > 0 and self.mission[first - 1][0] == 'headland':
            first -= 1
        return first

    def mid_turn_ahead(self):
        """Distance to the middle of this turn while the operator still has to restart it there, else None.

        A turn is the headland run between two survey lines (a driven U-turn, or the sideways leg between
        two spot turns); its middle is half its length along the planned path.
        """
        first = self.turn_first_step()
        if not self.settings['wait_mid_turn'] or self.state != 'HEADLAND' or first is None \
                or first == self.waited_turn:
            return None
        half = 0.5 * self.steps_length(first, self.run_end())
        return float(self.run_remaining()) - half

    def plan(self):
        """The survey layout as the dashboard's Test lines form shows it."""
        spacing = self.settings['line_spacing']
        return {'lines': int(round(self.settings['grid_width'] / abs(spacing))) + 1 if spacing else 1,
                'length': self.settings['grid_length'], 'spacing': abs(spacing),
                'side': 'left' if spacing > 0 else 'right', 'headland': self.settings['headland'],
                'anchored': bool(self.settings['anchor_to_origin']),
                'custom': any(self.settings[name] != self.site_layout[name] for name in PLAN_SETTINGS),
                'site': os.path.basename(self.settings['site_file'])}

    def saved_plans(self):
        """{site file: {'settings': {...}, 'saved': time}} from plan_file; {} when there is none."""
        try:
            with open(os.path.expanduser(self.settings['plan_file'])) as file:
                plans = json.load(file)
            return plans if isinstance(plans, dict) else {}
        except (OSError, ValueError):
            return {}

    def save_plan(self, settings):
        """Stores (or with None removes) this site's test lines in plan_file."""
        site = self.settings['site_file']
        if not site:
            return
        plans = self.saved_plans()
        if settings is None:
            plans.pop(site, None)
        else:
            plans[site] = {'settings': settings, 'saved': time.strftime('%Y-%m-%d %H:%M')}
        path = os.path.expanduser(self.settings['plan_file'])
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as file:
                json.dump(plans, file, indent=1)
        except OSError as error:
            self.get_logger().warn(f'Test lines not saved: {error}')

    def plan_text(self):
        p = self.plan()
        return (f'{p["lines"]} x {p["length"]:g} m, {p["spacing"]:g} m apart to the {p["side"]}, '
                f'headland {p["headland"]:g} m')

    def relay(self):
        """The new layout on the same corner and bearing, back in idle at line 1 until Start."""
        if self.mission:
            self.restart()
        else:
            self.survey_started = False

    def on_plan(self, message):
        """Dashboard Test lines: lay out a new grid on the same corner and bearing, back in idle until Start."""
        if self.mode == 'autonomous':
            self.get_logger().warn('Test lines ignored while surveying: pause first')
            return
        try:
            plan = json.loads(message.data)
            if plan.get('reset'):
                self.settings.update(self.site_layout)
                self.save_plan(None)
                self.get_logger().info(f'Back to the site file lines: {self.plan_text()}')
                self.relay()
                return
            lines, length = int(plan['lines']), float(plan['length'])
            spacing, headland = float(plan['spacing']), float(plan.get('headland', self.settings['headland']))
            side = plan.get('side', 'right')
        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().warn(f'Test lines not understood: {error}')
            return
        if not (1 <= lines <= 40 and 1.0 <= length <= 300.0 and 0.5 <= spacing <= 30.0 and 0.0 <= headland <= 30.0
                and side in ('left', 'right')):
            self.get_logger().warn(f'Test lines out of range: {plan}')
            return
        layout = {'grid_width': (lines - 1) * spacing, 'grid_length': length, 'headland': headland,
                  'line_spacing': spacing if side == 'left' else -spacing}
        self.settings.update(layout)
        self.save_plan(layout)
        self.get_logger().info(f'Test lines: {self.plan_text()}')
        self.relay()

    def line_starts(self):
        """Index of the first step of every survey line; detours splice extra steps into a line."""
        return [index for index, step in enumerate(self.mission)
                if step[0] == 'drive' and (index == 0 or self.mission[index - 1][0] != 'drive')]

    def mission_for(self, bearing, origin):
        """Builds the mission for a grid at the given bearing and origin."""
        return generate_survey_mission(
            self.settings['grid_width'], self.settings['grid_length'], self.settings['line_spacing'],
            bearing, origin, self.settings['turn_radius'], self.settings['headland'],
            self.settings['turn_segment_length'])

    def steering_target(self):
        """The pure-pursuit lookahead point while driving a step, for the dashboard; None otherwise."""
        if self.state not in ('SURVEYING', 'HEADLAND') or self.step_index >= len(self.mission) \
                or self.mission[self.step_index][0] == 'turn':
            return None
        return [round(float(value), 2) for value in self.lookahead_point()]

    def goal(self):
        """End point of the current survey line step, for the dashboard; None on a turn."""
        if self.step_index < len(self.mission) and self.mission[self.step_index][0] == 'drive':
            return [round(float(value), 2) for value in self.mission[self.step_index][2]]
        return None

    def publish_path(self):
        """Publishes the route as generated (detours never drawn) and the survey lines' real ends."""
        route = [point for step in self.mission if step[0] != 'turn' for point in step[1:]]
        self.path_publisher.publish(path_message(route))
        self.lines_publisher.publish(path_message([point for line in self.grid_survey_lines() for point in line]))

    def on_fix(self, message):
        """GNSS position: the first fix lays out the survey, every fix corrects the estimator."""
        # Without a fix the driver still publishes, with status -1 and NaN coordinates; taking one as the first
        # fix laid the survey out at NaN and left the pose NaN for good (seen indoors, 20 Nov)
        if (message.status.status < NavSatStatus.STATUS_FIX
                or not (np.isfinite(message.latitude) and np.isfinite(message.longitude))):
            return
        position = self.tangent_plane.to_local(message.latitude, message.longitude)
        if not self.has_fix:
            self.start_survey(position)
        self.estimator.update_position(position)

    def start_survey(self, antenna_position):
        """No alignment run: the rover stands facing along line 1, and GNSS course corrects that once it moves."""
        bearing = self.settings['grid_bearing']
        self.estimator.state[2] = bearing
        self.estimator.state[:2] = self.estimator.antenna_to_base(antenna_position)
        if self.settings['anchor_to_origin']:
            origin = np.zeros(2)
        else:
            # Line 1's run-in starts where the rover stands, so the grid begins one headland ahead
            origin = self.estimator.position + self.settings['headland'] * np.array([np.cos(bearing), np.sin(bearing)])
        self.grid = (bearing, origin)
        self.mission = self.mission_for(bearing, origin)
        self.publish_path()
        self.has_fix = True
        self.get_logger().info(f'Survey laid out at {np.degrees(bearing):+.1f} deg, {len(self.mission)} mission steps')

    def on_velocity(self, message):
        """GNSS velocity: its direction of travel corrects the estimated heading."""
        course = self.estimator.update_course(np.array([message.twist.linear.x, message.twist.linear.y]),
                                              self.yaw_rate)
        if course is not None and self.imu_heading_fresh():
            self.log_info(self.imu_aligner.add_course(course, self.imu_heading, self.yaw_rate))

    def imu_heading_fresh(self):
        """True when an IMU Kalman heading arrived within imu_heading_timeout."""
        return (self.imu_heading_at is not None
                and (self.get_clock().now() - self.imu_heading_at).nanoseconds * 1e-9
                < self.settings['imu_heading_timeout'])

    def on_imu_heading(self, message):
        """IMU Kalman heading (rad, IMU frame) from imu_processing heading_live; applied in control_step."""
        self.imu_heading = message.data
        self.imu_heading_at = self.get_clock().now()

    def on_mag_heading(self, message):
        """Magnetometer-only heading (rad, IMU frame); shown on the dashboard, not used by the EKF."""
        self.mag_heading = message.data

    def correct_with_imu_heading(self):
        """Checks the IMU heading on turns, then applies it to the EKF once it has passed."""
        if not self.has_fix or not self.imu_heading_fresh():
            return
        if self.imu_aligner.stage == 'checking':
            result = self.imu_aligner.track_turn(self.imu_heading, self.estimator.heading, self.yaw_rate)
            if result is not None:
                passed, report = result
                if passed:
                    self.get_logger().info(report)
                else:
                    self.get_logger().error(report)
        if self.imu_aligner.stage != 'active':
            return
        self.imu_innovation, applied = self.estimator.update_heading(
            self.imu_aligner.to_map(self.imu_heading), self.settings['imu_heading_noise'],
            self.settings['imu_heading_gate'])
        if not applied:
            self.imu_rejected += 1
            self.get_logger().warn(f'IMU heading rejected: {np.degrees(self.imu_innovation):+.1f} deg from the EKF',
                                   throttle_duration_sec=2.0)
        self.log_info(self.imu_aligner.record(applied))

    def log_info(self, line):
        """Logs a line from the IMU aligner, if it returned one."""
        if line:
            self.get_logger().info(line)

    def on_odometry(self, message):
        """Chassis speed, used to predict the motion between GNSS fixes; its yaw rate stands in without the IMU."""
        self.measured_speed = message.twist.twist.linear.x
        self.chassis_yaw_rate = message.twist.twist.angular.z
        self.check_imu_turns()
        if not self.imu_fresh() or not self.imu_trusted:
            if not self.imu_lost_logged and self.imu_at is not None:
                self.get_logger().warn('IMU yaw rate lost: using the chassis yaw rate until it is back')
            self.imu_lost_logged = self.imu_at is not None
            self.yaw_rate = self.chassis_yaw_rate

    def check_imu_turns(self):
        """Stops trusting an IMU that stays still while the chassis clearly turns; trusts it again once it turns."""
        if not self.imu_fresh():
            self.imu_disagree_since = None
            return
        chassis_turning = abs(self.chassis_yaw_rate) > self.settings['imu_check_rate']
        imu_still = abs(self.imu_yaw_rate) < self.settings['imu_still_rate']
        now = self.get_clock().now()
        if chassis_turning and imu_still:
            if self.imu_disagree_since is None:
                self.imu_disagree_since = now
            elif self.imu_trusted and \
                    (now - self.imu_disagree_since).nanoseconds * 1e-9 > self.settings['imu_check_time']:
                self.imu_trusted = False
                self.get_logger().warn('The chassis turns but the IMU does not (loose or not on the rover?): '
                                       'using the chassis yaw rate')
            return
        self.imu_disagree_since = None
        if not self.imu_trusted and chassis_turning and not imu_still:
            self.imu_trusted = True
            self.get_logger().info('The IMU turns with the rover again: using the IMU yaw rate')

    def imu_fresh(self):
        """True when an IMU yaw rate arrived within imu_timeout."""
        return (self.imu_at is not None
                and (self.get_clock().now() - self.imu_at).nanoseconds * 1e-9 < self.settings['imu_timeout'])

    def on_chassis_odometry(self, message):
        """Without an IMU the chassis feedback is the only yaw rate the estimator can integrate."""
        self.measured_speed = message.twist.twist.linear.x
        self.yaw_rate = message.twist.twist.angular.z

    def on_imu(self, message):
        """IMU: yaw rate for the estimator, roll and pitch for the LiDAR ground filter."""
        if self.imu_lost_logged:
            self.get_logger().info('IMU yaw rate back')
            self.imu_lost_logged = False
        self.imu_at = self.get_clock().now()
        self.imu_yaw_rate = message.angular_velocity.z
        if self.imu_trusted:
            self.yaw_rate = message.angular_velocity.z
        self.attitude = roll_pitch(message.orientation)

    def on_scan(self, message):
        """LiDAR scan: keeps the returns that are obstacles ahead and places them on the map."""
        points = scan_points(message, self.attitude, self.settings['lidar_height'],
                             self.settings['minimum_obstacle_height'],
                             self.settings['range_step_threshold'],
                             self.settings['maximum_object_angle'], self.settings['lidar_yaw'],
                             self.settings['detection_field_of_view'], self.settings['obstacle_range'])
        self.obstacle_points = to_world(points, self.estimator.position, self.estimator.heading,
                                        self.settings['lidar_offset'])
        header = Header(stamp=message.header.stamp, frame_id='map')
        self.obstacle_publisher.publish(create_cloud_xyz32(
            header, [(float(x), float(y), 0.0) for x, y in self.obstacle_points]))

    def on_emergency_stop(self, message):
        """Dashboard emergency stop; releasing it restarts the survey from line 1."""
        if self.emergency_stop and not message.data:
            self.restart()
        self.emergency_stop = message.data

    def restart(self):
        """Clearing an emergency stop restarts the survey from line 1 on the same grid, in idle until Start."""
        self.step_index = 0
        self.waited_line = 1
        self.waited_turn = None
        self.survey_line = None
        self.detour_offset = 0.0
        self.turn_target = None
        self.obstacle_points = np.empty((0, 2))
        self.route = []
        self.survey_started = False
        if self.mission:
            self.mission = self.mission_for(*self.grid)
            self.publish_path()
        self.publish_route()
        self.mode = 'idle'
        self.halt()
        self.get_logger().info('emergency stop cleared: survey reset to line 1, waiting for Start')

    def new_imu_aligner(self):
        """IMU heading aligner in its first stage (learning, or checking a fixed offset)."""
        return ImuHeadingAligner(
            self.settings['imu_heading_mode'], self.settings['imu_heading_offset'],
            self.settings['imu_offset_samples'], self.settings['imu_learning_yaw_rate'],
            self.settings['imu_turn_rate'], self.settings['imu_minimum_turn'],
            self.settings['imu_turn_tolerance'], self.settings['imu_rejection_limit'])

    def on_reset_heading(self, _message):
        """Heading back to its starting reference: 0 before a GNSS fix, else the direction of line 1.

        For comparing the EKF with the IMU from a common start, and for re-placing the rover along line 1.
        Refused while surveying: a heading jump would make the rover swerve.
        """
        if self.mode == 'autonomous':
            self.get_logger().warn('Orientation reset refused while surveying: pause first')
            return
        heading = self.grid[0] if self.has_fix else 0.0
        self.estimator.state[2] = heading
        self.estimator.covariance[2, :] = 0.0
        self.estimator.covariance[:, 2] = 0.0
        self.estimator.covariance[2, 2] = self.settings['initial_heading_noise'] ** 2
        # The learned IMU offset and an unfinished spot turn belong to the old reference
        self.imu_aligner = self.new_imu_aligner()
        self.imu_innovation, self.imu_rejected = None, 0
        self.turn_target = None
        self.get_logger().info(f'Orientation reset: heading {np.degrees(heading):+.1f} deg'
                               + (' (direction of line 1)' if self.has_fix else ' (starting orientation)'))

    def on_mode(self, message):
        """idle holds the rover, manual hands cmd_vel to the operator, autonomous runs the survey."""
        self.mode = message.data
        if self.mode == 'autonomous' and not self.survey_started:
            # The first Start of this layout: the driven route begins here, not where the rover was carried
            self.survey_started = True
            self.route = []
        self.get_logger().info(f'mode -> {self.mode}')
        # Leaving autonomy must not leave the last drive command running
        self.halt()

    def drive_frame(self):
        """Unit direction, distance still to run, and signed offset from the current straight run."""
        _, start, end = self.mission[self.step_index]
        offset = end - start
        length = float(np.hypot(*offset))
        direction = offset / length
        travel = self.estimator.position - start
        normal = np.array([-direction[1], direction[0]])
        return direction, length - float(travel @ direction), float(travel @ normal)

    def heading_error(self, target):
        """Signed angle from the estimated heading to the target heading."""
        return wrap_to_pi(target - self.estimator.heading)

    def rotation_settled(self, target):
        """True when a spot turn has reached its heading and stopped rotating."""
        return (abs(self.heading_error(target)) < self.settings['rotation_tolerance']
                and abs(self.yaw_rate) < self.settings['rotation_settled_rate'])

    def braking_distance(self):
        """Distance needed to stop from the commanded speed."""
        return self.commanded_speed ** 2 / (2.0 * self.settings['max_deceleration'])

    def next_state(self):
        """Decides the state for this control step from the mission, the obstacles and the pose."""
        if self.emergency_stop:
            return 'STOPPED'
        settling = (self.get_clock().now() - self.started_at).nanoseconds * 1e-9
        if not self.has_fix or settling < self.settings['startup_delay']:
            return 'WAITING_FOR_FIX'
        if self.step_index >= len(self.mission):
            return 'COMPLETE'

        if self.mission[self.step_index][0] == 'turn':
            return 'TURNING'

        hold_distance = self.settings['obstacle_standoff'] + self.braking_distance()
        if self.state == 'HOLDING':
            hold_distance += self.settings['hold_hysteresis']
        if self.blocking_distance() < hold_distance:
            return 'HOLDING'
        if abs(self.drive_frame()[2]) > self.settings['path_deviation_limit']:
            return 'LOST'
        return 'SURVEYING' if self.mission[self.step_index][0] == 'drive' else 'HEADLAND'

    def run_end(self):
        """Index one past the last step of the current run: a survey line or a headland turn."""
        kind = self.mission[self.step_index][0]
        index = self.step_index
        while index < len(self.mission) and self.mission[index][0] == kind:
            index += 1
        return index

    def steps_length(self, first, last):
        """Total length of the mission steps first..last-1."""
        return sum(float(np.hypot(*(end - start))) for _, start, end in self.mission[first:last])

    def run_remaining(self):
        """Distance left in this run; along the original line while a detour is spliced into it."""
        if self.mission[self.step_index][0] == 'drive':
            start, end = self.survey_line
            along = line_frame(self.estimator.position[None, :], start, end)[0][0]
            return float(np.hypot(*(end - start))) - along
        return self.drive_frame()[1] + self.steps_length(self.step_index + 1, self.run_end())

    def stop_ahead(self):
        """Index of the next spot turn, or the mission end: the only places the rover must stop."""
        index = self.run_end()
        while index < len(self.mission) and self.mission[index][0] != 'turn':
            index += 1
        return index

    def blocking_distance(self):
        """Distance along the planned drive steps to the first return inside the swept corridor."""
        corridor = self.settings['rover_half_width'] + self.settings['obstacle_clearance']
        travelled = 0.0
        for index in range(self.step_index, self.run_end()):
            _, start, end = self.mission[index]
            length = float(np.hypot(*(end - start)))
            along, across = line_frame(self.obstacle_points, start, end)
            entry = line_frame(self.estimator.position[None, :], start, end)[0][0] if index == self.step_index else 0.0
            inside = (along > entry) & (along < length) & (np.abs(across) < corridor)
            if inside.any():
                return travelled + float(along[inside].min()) - entry
            travelled += length - entry
        return np.inf

    def avoid_obstacles(self):
        """Splices a detour into the run when the corridor ahead is blocked within lookahead."""
        if not self.blocking_distance() < self.settings['detour_lookahead']:
            return

        start, end = self.survey_line
        along, across = line_frame(self.obstacle_points, start, end)
        s_now, d_now = (value[0] for value in line_frame(self.estimator.position[None, :], start, end))
        planned = np.array([point for step in self.mission[self.step_index:self.run_end()]
                            for point in step[1:]])
        planned_across = line_frame(planned, start, end)[1]
        corridor = self.settings['rover_half_width'] + self.settings['obstacle_clearance']
        lane = ((along > s_now) & (along < s_now + self.settings['detour_lookahead'])
                & (across > planned_across.min() - corridor)
                & (across < planned_across.max() + corridor))
        margin = self.settings['obstacle_clearance'] + self.settings['obstacle_hysteresis']
        if not lane.any():
            return
        # Plan around the nearest object only; a second one further on gets its own plan later
        group_along, group_across = nearest_group(along[lane], across[lane], 2.0 * margin)
        room = group_along.min() - margin - s_now
        committed = np.sign(self.detour_offset)
        offset = lateral_offset(group_across.min(), group_across.max(),
                                self.settings['rover_half_width'], margin, committed)
        if abs(offset) < self.settings['arrival_tolerance']:
            return
        # No room for a ramp: keep the lateral position and only extend the hold along the line
        if room < self.settings['detour_segment_length']:
            offset = d_now
        slope_now = -np.tan(self.heading_error(np.arctan2(*(end - start)[::-1])))
        self.mission[self.step_index:self.run_end()] = plan_detour(
            start, end, s_now, d_now, slope_now, (group_along.min(), group_along.max()), offset,
            margin, self.settings['cruise_speed'], self.settings['detour_lateral_acceleration'],
            self.settings['detour_segment_length'])
        self.detour_offset = offset
        self.get_logger().info(f'detour {offset:+.2f} m around {len(group_along)} returns '
                               f'{group_along.min() - s_now:.1f} m ahead, extent '
                               f'{group_across.min():+.2f}..{group_across.max():+.2f}, committed {committed:+.0f}')

    def rotate_command(self, target):
        """Rate damping is needed — proportional control alone limit-cycles on this mass."""
        effort = (self.settings['heading_gain'] * self.heading_error(target)
                  - self.settings['rotation_damping'] * self.yaw_rate)
        limit = self.settings['rotation_rate']

        command = Twist()
        command.angular.z = float(np.clip(effort, -limit, limit))
        return command

    def lookahead_point(self):
        """The point lookahead_distance further along the planned path than the rover's foot on it.

        The path runs on through lines, detours and U-turns up to the next spot turn; past its end it
        carries straight on, so the point is always a full lookahead away.
        """
        _, start, end = self.mission[self.step_index]
        direction = (end - start) / np.hypot(*(end - start))
        foot = start + direction * np.clip((self.estimator.position - start) @ direction, 0.0, np.hypot(*(end - start)))
        reach, index = self.settings['lookahead_distance'], self.step_index
        while True:
            _, start, end = self.mission[index]
            to_end = float(np.hypot(*(end - foot)))
            following = index + 1
            if reach <= to_end or following >= len(self.mission) or self.mission[following][0] == 'turn':
                return foot + reach * (end - start) / np.hypot(*(end - start))
            reach, foot, index = reach - to_end, end, following

    def drive_command(self, target, remaining):
        """Pure pursuit: the arc through the lookahead point, so turns start before the rover reaches them."""
        self.commanded_speed = min(self.settings['cruise_speed'], float(np.sqrt(
            2.0 * self.settings['max_deceleration'] * remaining)))
        offset = target - self.estimator.position
        bearing_error = self.heading_error(np.arctan2(offset[1], offset[0]))
        curvature = 2.0 * np.sin(bearing_error) / np.hypot(*offset)
        limit = self.settings['max_angular_velocity']

        command = Twist()
        command.linear.x = self.commanded_speed
        command.angular.z = float(np.clip(self.commanded_speed * curvature, -limit, limit))
        return command

    def halt(self):
        """Commands zero speed."""
        self.commanded_speed = 0.0
        self.command_publisher.publish(Twist())

    def control_step(self):
        """One 20 Hz cycle: predict the pose, replan around obstacles, pick the state, drive."""
        if self.started_at is None:
            self.started_at = self.get_clock().now()

        self.estimator.standing = (abs(self.measured_speed) < self.settings['halt_speed']
                                   and abs(self.yaw_rate) < self.settings['standing_yaw_rate'])
        self.estimator.predict(self.measured_speed, self.yaw_rate, self.settings['control_period'])
        self.correct_with_imu_heading()
        self.publish_pose()
        self.publish_status()
        if self.has_fix:
            self.record_route()
        # manual: another node drives; idle: paused by the operator, progress is kept
        if self.mode == 'manual':
            return
        if self.mode == 'idle':
            self.halt()
            return

        # Replan first, then decide: a hold must only fire if the freshest plan is still blocked
        if self.step_index < len(self.mission) and self.mission[self.step_index][0] == 'drive':
            if self.survey_line is None:
                self.survey_line = self.mission[self.step_index][1:]
            self.avoid_obstacles()

        state = self.next_state()
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state} (step {self.step_index})')
            self.state = state

        if state in HALTED_STATES:
            self.halt()
            return

        if state == 'TURNING':
            self.commanded_speed = 0.0
            if self.turn_target is None:
                self.turn_target = wrap_to_pi(self.estimator.heading
                                              + self.mission[self.step_index][1])
            if self.rotation_settled(self.turn_target):
                self.turn_target = None
                self.survey_line = None
                self.detour_offset = 0.0
                self.step_index += 1
                self.halt()
                return
            self.command_publisher.publish(self.rotate_command(self.turn_target))
            return

        remaining = self.run_remaining()
        # Stop halfway round each turn until the operator presses Start (wait_mid_turn)
        mid_turn = self.mid_turn_ahead()
        if mid_turn is not None and mid_turn <= self.settings['arrival_tolerance']:
            self.waited_turn = self.turn_first_step()
            self.mode = 'idle'
            self.halt()
            self.get_logger().info(f'halfway round the turn to line {self.current_line() + 1}: waiting for Start')
            return
        # Stop at the start of each new survey line until the operator presses Start
        line_start = self.line_start_ahead()
        if line_start is not None and line_start <= self.settings['arrival_tolerance']:
            self.waited_line = self.current_line()
            self.mode = 'idle'
            self.halt()
            self.get_logger().info(f'at the start of line {self.waited_line}: waiting for Start')
            return
        if remaining > self.settings['arrival_tolerance']:
            # Move on to the next short step of this run once the current one is passed
            if self.drive_frame()[1] <= 0.0 and self.step_index + 1 < self.run_end():
                self.step_index += 1
            to_stop = remaining + self.steps_length(self.run_end(), self.stop_ahead())
            if line_start is not None:
                to_stop = min(to_stop, line_start)
            if mid_turn is not None:
                to_stop = min(to_stop, mid_turn)
            self.command_publisher.publish(self.drive_command(self.lookahead_point(), to_stop))
            return

        # A line flows straight into its headland turn and back; only a spot turn needs a standstill
        if self.run_end() < self.stop_ahead():
            self.step_index = self.run_end()
            self.survey_line = None
            self.detour_offset = 0.0
            return

        # Stop fully before an in-place turn; a rolling rover slides straight through it
        self.halt()
        if abs(self.measured_speed) < self.settings['halt_speed']:
            self.step_index = self.run_end()
            self.survey_line = None
            self.detour_offset = 0.0


def main(args=None):
    rclpy.init(args=args)
    navigator = SurveyNavigator()
    rclpy.spin(navigator)
    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
