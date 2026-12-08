"""Saves the rover's real-time path and its projected (predicted) path during a run.

Subscribes to survey_status (the navigator's position, heading, speed, turn rate, steering target, state)
and gps/fix, and writes, every 0.1 s, one row with
    the real-time position (EKF, map frame, m) and heading,
    the projected position `horizon` seconds ahead (same model as the dashboard's "in 3 s"),
    the steering target (pure-pursuit lookahead point), cross-track, state, line, and the GPS fix.
When the node stops (Ctrl+C or the launch ending), or on a message to path_log/save (the dashboard's
"Save now" button), it pairs every projection with where the rover actually was `horizon` s later and
writes the error per row, a summary and a plot of both paths.

For the dashboard it publishes path_log (std_msgs/String, JSON, 1 Hz): the saved real path and predicted
positions (every 0.2 m), the prediction error over the last minute, and the run's folder and totals.

Output, one folder per run (parameter log_dir, default ~/temrover_path_logs):
    path_log.csv            everything per 0.1 s: real-time and projected path, steering target, GPS
    real_path.csv           the real path on its own: time, x, y, heading
    predicted_path.csv      the predicted path on its own: when each prediction was made, the time it is
                            for (horizon s later), and the predicted x, y, heading
    prediction_check.csv    each projection against the real position horizon s later, with the error
    summary.txt             distance driven, prediction error (mean, 95 %, max) while moving
    paths.png               survey lines, real path and predicted path as two lines
"""
import csv
import json
import math
import os
import signal
import time
from collections import deque

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Empty, String

from .prediction import predict, prediction_errors

COLUMNS = ['time_s', 'unix_time', 'state', 'mode', 'line', 'x', 'y', 'heading_deg', 'measured_speed',
           'yaw_rate', 'predicted_x', 'predicted_y', 'predicted_heading_deg', 'target_x', 'target_y',
           'cross_track', 'gps_latitude', 'gps_longitude', 'gps_fix']
# nmea_navsat_driver: status 2 is RTK; covariance tells fixed (about 0.02 m x HDOP) from float
GPS_FIX = {-1: 'no_fix', 0: 'standalone', 1: 'dgps'}
TRAIL_STEP = 0.2            # m between points of the real and predicted trails sent to the dashboard
TRAIL_POINTS = 5000         # at most this many trail points are sent (the CSV keeps everything)
ERROR_WINDOW = 60.0         # s of prediction error sent for the dashboard's plot
JUMP_M = 2.0                # a position step this big in one sample is a jump (EKF reset, GPS jump), not driving


class PathLogger(Node):
    def __init__(self):
        super().__init__('path_logger')
        self.horizon = float(self.declare_parameter('horizon', 3.0).value)
        self.period = float(self.declare_parameter('period', 0.1).value)
        folder = os.path.expanduser(self.declare_parameter('log_dir', '~/temrover_path_logs').value)
        self.folder = os.path.join(folder, time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.folder, exist_ok=True)
        self.file = open(os.path.join(self.folder, 'path_log.csv'), 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(COLUMNS)
        # The real and the predicted path also go to files of their own, one line each
        self.real_file = open(os.path.join(self.folder, 'real_path.csv'), 'w', newline='')
        self.real_writer = csv.writer(self.real_file)
        self.real_writer.writerow(['time_s', 'x', 'y', 'heading_deg'])
        self.predicted_file = open(os.path.join(self.folder, 'predicted_path.csv'), 'w', newline='')
        self.predicted_writer = csv.writer(self.predicted_file)
        self.predicted_writer.writerow(['made_at_s', 'for_time_s', 'predicted_x', 'predicted_y',
                                        'predicted_heading_deg'])
        self.rows, self.lines, self.fix = [], [], None
        self.started = None
        self.last_row = -1.0
        self.last_flush = time.time()
        # Live check for the dashboard: projections waiting until they come due, and the errors so far
        self.pending, self.errors, self.recent = deque(), [], deque()
        self.real_trail, self.predicted_trail = deque(maxlen=TRAIL_POINTS), deque(maxlen=TRAIL_POINTS)
        self.driven, self.saved_at = 0.0, None
        self.jumps = []             # times the position jumped: both lines break there
        self.create_subscription(String, 'survey_status', self.on_status, 10)
        self.create_subscription(NavSatFix, 'gps/fix', self.on_fix, 10)
        self.create_subscription(Path, 'survey_lines', self.on_lines,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Empty, 'path_log/save', self.on_save, 1)
        self.live = self.create_publisher(String, 'path_log', 1)
        self.create_timer(1.0, self.publish_live)
        self.get_logger().info(f'Saving real-time and projected ({self.horizon:.0f} s) path to {self.folder}')

    def on_lines(self, message):
        points = [(p.pose.position.x, p.pose.position.y) for p in message.poses]
        self.lines = [(points[i], points[i + 1]) for i in range(0, len(points) - 1, 2)]

    def on_fix(self, message):
        self.fix = message

    def gps_fields(self):
        if self.fix is None:
            return ['', '', '']
        status = self.fix.status.status
        if status == 2:
            kind = 'rtk_fixed' if math.sqrt(max(self.fix.position_covariance[0], 0.0)) < 0.1 else 'rtk_float'
        else:
            kind = GPS_FIX.get(status, str(status))
        return [f'{self.fix.latitude:.9f}', f'{self.fix.longitude:.9f}', kind]

    def on_status(self, message):
        now = time.time()
        if self.started is None:
            self.started = now
        t = now - self.started
        if t - self.last_row < self.period - 1e-3:
            return
        self.last_row = t
        try:
            s = json.loads(message.data)
            x, y, heading = float(s['x']), float(s['y']), math.radians(float(s['heading']))
        except (ValueError, KeyError, TypeError):
            return
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        # Nothing before the first Start: carrying or lining up the rover is not part of the run
        if not s.get('started', True):
            return
        speed = float(s.get('measured_speed', s.get('speed', 0.0)) or 0.0)
        rate = float(s.get('yaw_rate', 0.0) or 0.0)
        moving = abs(speed) >= 0.05 or abs(rate) >= 0.02
        predicted = predict(x, y, heading, speed, rate, self.horizon) if moving else None
        target = s.get('lookahead') or ['', '']
        row = [f'{t:.3f}', f'{now:.3f}', s.get('state', ''), s.get('mode', ''), s.get('line', ''),
               f'{x:.3f}', f'{y:.3f}', f'{math.degrees(heading):.2f}', f'{speed:.3f}', f'{rate:.4f}',
               *(([f'{predicted[0]:.3f}', f'{predicted[1]:.3f}', f'{math.degrees(predicted[2]):.2f}'])
                 if predicted else ['', '', '']),
               *target, f"{float(s.get('cross_track', 0.0)):.3f}", *self.gps_fields()]
        self.writer.writerow(row)
        self.real_writer.writerow([f'{t:.3f}', f'{x:.3f}', f'{y:.3f}', f'{math.degrees(heading):.2f}'])
        if predicted:
            self.predicted_writer.writerow([f'{t:.3f}', f'{t + self.horizon:.3f}', f'{predicted[0]:.3f}',
                                            f'{predicted[1]:.3f}', f'{math.degrees(predicted[2]):.2f}'])
        step = math.hypot(x - self.rows[-1][1], y - self.rows[-1][2]) if self.rows else 0.0
        jumped = step > JUMP_M
        if jumped:
            self.jumps.append(t)
            self.get_logger().warn(f'Position jumped {step:.1f} m: path lines break here')
        else:
            self.driven += step
        self.rows.append((t, x, y, predicted[:2] if predicted else None))
        self.check_live(t, x, y, predicted, jumped)
        if now - self.last_flush > 1.0:
            self.flush()
            self.last_flush = now

    def check_live(self, t, x, y, predicted, jumped=False):
        """Projections that come due now against the real position; trail points for the dashboard."""
        if jumped:
            # Projections made before a jump say nothing about prediction; start both lines afresh
            self.pending.clear()
            for trail in (self.real_trail, self.predicted_trail):
                if trail and trail[-1] is not None:
                    trail.append(None)
        while self.pending and self.pending[0][0] <= t + self.period / 2:
            due, px, py = self.pending.popleft()
            if abs(t - due) <= 0.15:
                error = math.hypot(x - px, y - py)
                self.errors.append(error)
                self.recent.append((round(t, 2), round(error, 3)))
        while self.recent and self.recent[0][0] < t - ERROR_WINDOW:
            self.recent.popleft()
        if predicted:
            self.pending.append((t + self.horizon, predicted[0], predicted[1]))
        last = self.real_trail[-1] if self.real_trail else None      # None also after a break: start again
        if last is None or math.hypot(x - last[0], y - last[1]) >= TRAIL_STEP:
            self.real_trail.append((round(x, 2), round(y, 2)))
            if predicted:
                self.predicted_trail.append((round(predicted[0], 2), round(predicted[1], 2)))
            elif self.predicted_trail and self.predicted_trail[-1] is not None:
                self.predicted_trail.append(None)          # standing still: a break in the predicted line

    def publish_live(self):
        values = sorted(self.errors)
        data = {
            'folder': self.folder, 'run': os.path.basename(self.folder), 'horizon': self.horizon,
            'seconds': round(self.rows[-1][0], 1) if self.rows else 0.0, 'samples': len(self.rows),
            'driven': round(self.driven, 1), 'saved_at': self.saved_at,
            'error_now': self.recent[-1][1] if self.recent else None,
            'error_mean': round(sum(values) / len(values), 3) if values else None,
            'error_p95': round(values[int(0.95 * (len(values) - 1))], 3) if values else None,
            'error_max': round(values[-1], 3) if values else None, 'checked': len(values),
            'real': list(self.real_trail), 'predicted': list(self.predicted_trail), 'errors': list(self.recent),
        }
        self.live.publish(String(data=json.dumps(data, separators=(',', ':'))))

    def flush(self):
        for f in (self.file, self.real_file, self.predicted_file):
            f.flush()

    def on_save(self, _message):
        self.flush()
        self.write_reports()
        self.publish_live()

    def finish(self):
        """Close the CSV and write the reports; called once when the node stops."""
        for f in (self.file, self.real_file, self.predicted_file):
            f.close()
        self.write_reports()

    def write_reports(self):
        """Prediction check, summary and plot of everything recorded so far."""
        if len(self.rows) < 2:
            self.get_logger().info('No path recorded')
            return
        times, xs, ys, predicted = zip(*self.rows)
        # Projections across a jump compare two different position estimates, not a prediction: leave them out
        errors = [(i, e) for i, e in prediction_errors(times, xs, ys, predicted, self.horizon)
                  if not any(times[i] < jump <= times[i] + self.horizon + 0.15 for jump in self.jumps)]
        with open(os.path.join(self.folder, 'prediction_check.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time_s', 'predicted_x', 'predicted_y', f'actual_x_{self.horizon:g}s_later',
                        f'actual_y_{self.horizon:g}s_later', 'error_m'])
            for i, error in errors:
                later = min(range(len(times)), key=lambda n: abs(times[n] - times[i] - self.horizon))
                w.writerow([f'{times[i]:.3f}', f'{predicted[i][0]:.3f}', f'{predicted[i][1]:.3f}',
                            f'{xs[later]:.3f}', f'{ys[later]:.3f}', f'{error:.3f}'])
        driven = self.driven
        values = sorted(e for _, e in errors)
        lines = [f'Run {os.path.basename(self.folder)}: {times[-1]:.0f} s, {len(times)} samples, {driven:.1f} m driven',
                 f'Projection horizon {self.horizon:g} s; {len(values)} projections checked against the real path']
        if self.jumps:
            lines.append(f'Position jumped {len(self.jumps)} time(s) (EKF reset or GPS jump): lines break there')
        if values:
            lines.append('Prediction error: mean %.2f m, 95 %% %.2f m, max %.2f m' % (
                sum(values) / len(values), values[int(0.95 * (len(values) - 1))], values[-1]))
        with open(os.path.join(self.folder, 'summary.txt'), 'w') as f:
            f.write('\n'.join(lines) + '\n')
        self.plot(times, xs, ys, predicted)
        for line in lines:
            self.get_logger().info(line)
        self.get_logger().info(f'Saved to {self.folder}')
        self.saved_at = time.strftime('%H:%M:%S')

    def plot(self, times, xs, ys, predicted):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except ImportError:
            return
        fig, ax = plt.subplots(figsize=(10, 7))
        for i, (a, b) in enumerate(self.lines):
            ax.plot([a[0], b[0]], [a[1], b[1]], color='#9db4d0', lw=1.5, label='survey line' if i == 0 else None)
        # NaN breaks a line: at position jumps (both lines) and where the rover stood still (predicted)
        breaks = set(self.jumps)
        gap = [t in breaks for t in times]
        ax.plot([math.nan if g else x for x, g in zip(xs, gap)], [math.nan if g else y for y, g in zip(ys, gap)],
                color='#1e63d6', lw=2.2, label='real path')
        px = [p[0] if p and not g else math.nan for p, g in zip(predicted, gap)]
        py = [p[1] if p and not g else math.nan for p, g in zip(predicted, gap)]
        ax.plot(px, py, color='#7c4dff', lw=1.6, alpha=0.85, label=f'predicted path ({self.horizon:g} s ahead)')
        ax.set_aspect('equal', 'datalim')
        ax.set_xlabel('East (m)')
        ax.set_ylabel('North (m)')
        ax.grid(True, color='#e1e0d9')
        ax.legend(loc='best', fontsize=9)
        ax.set_title(f'Real and predicted path, {os.path.basename(self.folder)}')
        fig.tight_layout()
        fig.savefig(os.path.join(self.folder, 'paths.png'), dpi=120)
        plt.close(fig)


def main(args=None):
    # Handle Ctrl+C and SIGTERM (launch shutting down) here, so the summary and plot are still written
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = PathLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
