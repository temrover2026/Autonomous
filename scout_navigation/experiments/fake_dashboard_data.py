#!/usr/bin/env python3
"""Fake rover data for the operator dashboard: a rover driving a small survey, no hardware or Gazebo.

Publishes what web/index.html reads (survey_status, estimated_pose, survey_lines/path, driven_route,
gps/fix RTK fixed, odom, IMU topics) for a rover driving line 1 east, a U-turn, line 2 west, a U-turn,
line 3 east, then starting over. The survey_status includes lookahead and measured_speed, so the map
shows the predicted position in 3 s and the steering target.

    source /opt/ros/humble/setup.bash && source ~/workspace/install/setup.bash
    ros2 launch scout_navigation dashboard.launch.py &          # page on http://localhost:8000
    python3 experiments/fake_dashboard_data.py
Use a private ROS_DOMAIN_ID (e.g. export ROS_DOMAIN_ID=77) so nothing else on the network sees it.
"""
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String

LENGTH, SPACING, RADIUS, SPEED, LOOKAHEAD = 30.0, 5.0, 2.5, 0.9, 1.5
LINES = [((0.0, 0.0), (LENGTH, 0.0)), ((LENGTH, SPACING), (0.0, SPACING)), ((0.0, 2 * SPACING), (LENGTH, 2 * SPACING))]
LAT0, LON0 = -37.7985, 144.9606


def segments():
    """The route as (kind, data, length): straight lines and semicircular U-turns between them."""
    out = []
    for i, (a, b) in enumerate(LINES):
        out.append(('line', (a, b), math.dist(a, b)))
        if i + 1 < len(LINES):
            centre = (b[0], b[1] + RADIUS)
            turn = 1.0 if b[0] > a[0] else -1.0        # left turn at the east end, right turn at the west end
            out.append(('arc', (centre, turn), math.pi * RADIUS))
    return out


SEGMENTS = segments()
TOTAL = sum(length for _, _, length in SEGMENTS)


def pose_at(s):
    """(x, y, yaw, yaw_rate, line index or None) at distance s along the route."""
    s %= TOTAL
    line = 0
    for kind, data, length in SEGMENTS:
        if s <= length:
            if kind == 'line':
                (ax, ay), (bx, by) = data
                f = s / length
                return ax + f * (bx - ax), ay + f * (by - ay), math.atan2(by - ay, bx - ax), 0.0, line
            # Half circle round the centre between the lines, starting below it (angle -90 deg):
            # anticlockwise for a left turn (turn = +1), clockwise for a right turn (turn = -1)
            (cx, cy), turn = data
            phi = -math.pi / 2 + turn * s / RADIUS
            x, y = cx + RADIUS * math.cos(phi), cy + RADIUS * math.sin(phi)
            return x, y, phi + turn * math.pi / 2, turn * SPEED / RADIUS, None
        s -= length
        if kind == 'line':
            line += 1
    return pose_at(0.0)


def path(points, stamp):
    m = Path()
    m.header.frame_id, m.header.stamp = 'map', stamp
    for x, y in points:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.w = 1.0
        m.poses.append(p)
    return m


class Fake(Node):
    def __init__(self):
        super().__init__('fake_dashboard_data')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.lines_pub = self.create_publisher(Path, 'survey_lines', latched)
        self.plan_pub = self.create_publisher(Path, 'survey_path', latched)
        self.route_pub = self.create_publisher(Path, 'driven_route', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'estimated_pose', 10)
        self.status_pub = self.create_publisher(String, 'survey_status', 10)
        self.fix_pub = self.create_publisher(NavSatFix, 'gps/fix', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/gyr_cal', 10)
        self.heading_pubs = {name: self.create_publisher(Float64, 'imu/' + name, 10)
                             for name in ('heading_kalman', 'heading/gyro', 'heading/mag')}
        self.s, self.route, self.tick = 0.0, [], 0
        now = self.get_clock().now().to_msg()
        self.lines_pub.publish(path([p for line in LINES for p in line], now))
        self.plan = path([pose_at(d)[:2] for d in [i * 0.5 for i in range(int(TOTAL / 0.5) + 1)]], now)
        self.plan_pub.publish(self.plan)
        self.create_timer(0.05, self.step)

    def step(self):
        dt = 0.05
        self.s += SPEED * dt
        self.tick += 1
        x, y, yaw, rate, line = pose_at(self.s)
        # A little weave so cross-track and heading plots have something to show
        wobble = 0.08 * math.sin(self.s / 3.0) if line is not None else 0.0
        y_shown = y + wobble
        now = self.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'map', now
        pose.pose.position.x, pose.pose.position.y = x, y_shown
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(pose)
        lx, ly = pose_at(self.s + LOOKAHEAD)[:2]
        gx, gy = (LINES[line][1] if line is not None else (lx, ly))
        status = {
            'state': 'SURVEYING' if line is not None else 'TURNING', 'mode': 'autonomous', 'emergency_stop': False,
            'x': x, 'y': y_shown, 'yaw_rate': rate, 'fix': True, 'extent': [2 * SPACING, LENGTH],
            'corridor': 0.6, 'towed_length': 0.0, 'lidar_yaw': 0.0,
            'goal': [gx, gy] if line is not None else None,
            'lookahead': [round(lx, 2), round(ly, 2)] if line is not None else None,
            'measured_speed': SPEED, 'line': (line if line is not None else 0) + 1,
            'waiting_at_line_start': False, 'lines': len(LINES), 'speed': SPEED,
            'heading': math.degrees(yaw), 'cross_track': wobble, 'detour': 0.0, 'obstacles': 0, 'blocked_in': 99.0,
            'heading_std': 0.02, 'imu_live': True, 'imu_stage': 'disabled', 'imu_heading': None, 'mag_heading': None,
            'imu_offset': None, 'imu_offset_progress': 0.0, 'imu_innovation': None, 'imu_rejected': 0,
        }
        self.status_pub.publish(String(data=json.dumps(status)))
        odom = Odometry()
        odom.header.stamp = now
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = SPEED, rate
        self.odom_pub.publish(odom)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = now, 'imu_link'
        imu.angular_velocity.z = rate
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = 0.15, -0.05, 9.80
        self.imu_pub.publish(imu)
        for name, pub in self.heading_pubs.items():
            pub.publish(Float64(data=math.atan2(math.sin(yaw + 1.2), math.cos(yaw + 1.2))))
        if self.tick % 2 == 0:                                       # GPS at 10 Hz, RTK fixed
            fix = NavSatFix()
            fix.header.stamp, fix.header.frame_id = now, 'gps_link'
            fix.status.status, fix.status.service = NavSatStatus.STATUS_GBAS_FIX, NavSatStatus.SERVICE_GPS
            fix.latitude = LAT0 + math.degrees(y_shown / 6378137.0)
            fix.longitude = LON0 + math.degrees(x / (6378137.0 * math.cos(math.radians(LAT0))))
            fix.position_covariance = [8.1e-5, 0.0, 0.0, 0.0, 8.1e-5, 0.0, 0.0, 0.0, 3.2e-4]
            self.fix_pub.publish(fix)
        if self.tick % 5 == 0:
            self.route.append((x, y_shown))
            self.route = self.route[-2000:]
        if self.tick % 40 == 0:
            self.route_pub.publish(path(self.route, now))
            # Resent every 2 s so a dashboard opened later still gets the lines and the plan
            self.lines_pub.publish(path([p for line in LINES for p in line], now))
            self.plan_pub.publish(self.plan)


def main():
    rclpy.init()
    rclpy.spin(Fake())


if __name__ == '__main__':
    main()
