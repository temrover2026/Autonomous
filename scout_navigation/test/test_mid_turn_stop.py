"""wait_mid_turn: the rover stops halfway round every turn between lines, and only there, until Start.

Closed loop without hardware: the navigator's own speed and turn commands are fed back as perfect odometry,
Start is pressed whenever it waits, and the stops are checked against the middle of each planned turn.
"""
import numpy as np
import pytest
import rclpy

from scout_navigation.survey_navigator import SurveyNavigator


SETTINGS = {
    # South Lawn north, three lines: 30 m long, 5 m apart stepping right, driven U-turns
    'grid_width': 10.0, 'grid_length': 30.0, 'line_spacing': -5.0, 'turn_radius': 2.5, 'headland': 5.0,
    'grid_bearing': 0.0, 'lookahead_distance': 2.5, 'cruise_speed': 0.95, 'anchor_to_origin': False,
    'wait_at_line_start': True, 'wait_mid_turn': True, 'startup_delay': 0.0,
}


@pytest.fixture
def navigator():
    initialised_here = not rclpy.ok()
    if initialised_here:
        rclpy.init()
    node = SurveyNavigator()
    # The navigator reads these from self.settings when it lays out and drives the mission
    node.settings.update(SETTINGS)
    node.mode = 'autonomous'
    yield node
    node.destroy_node()
    if initialised_here:
        rclpy.shutdown()


def drive(node, seconds=400.0):
    """Runs the control loop; returns (position, status) at every stop for the operator, and the final state."""
    commands = []
    node.command_publisher.publish = commands.append
    node.started_at = node.get_clock().now()
    node.start_survey(np.array([-0.3, 0.0]))          # antenna 0.3 m behind the centre, rover at the origin
    stops, period = [], node.settings['control_period']
    for _ in range(int(seconds / period)):
        node.control_step()
        if node.state == 'COMPLETE':
            break
        if node.mode == 'idle':
            status = {'mid_turn': node.waited_turn is not None and node.waited_turn == node.turn_first_step(),
                      'line': node.current_line()}
            stops.append((node.estimator.position.copy(), status))
            node.mode = 'autonomous'                   # the operator presses Start
            continue
        command = commands[-1] if commands else None
        node.measured_speed = command.linear.x if command else 0.0
        node.yaw_rate = command.angular.z if command else 0.0
    return stops, node.state


def turn_middles(node):
    """Point halfway along each headland run (each turn between two lines) of the planned mission."""
    middles, index = [], 0
    while index < len(node.mission):
        if node.mission[index][0] != 'headland':
            index += 1
            continue
        first = index
        while index < len(node.mission) and node.mission[index][0] == 'headland':
            index += 1
        points = np.array([node.mission[first][1]] + [step[2] for step in node.mission[first:index]])
        lengths = np.r_[0.0, np.cumsum(np.hypot(*np.diff(points, axis=0).T))]
        half = lengths[-1] / 2.0
        k = np.searchsorted(lengths, half) - 1
        f = (half - lengths[k]) / (lengths[k + 1] - lengths[k])
        middles.append(points[k] + f * (points[k + 1] - points[k]))
    return middles


def test_stops_halfway_round_each_turn_and_nowhere_else(navigator):
    stops, final = drive(navigator)
    middles = turn_middles(navigator)
    assert final == 'COMPLETE'
    assert len(middles) == 2                           # three lines, two turns
    assert len(stops) == 2                             # one stop per turn, none at the line starts
    for (position, status), middle in zip(stops, middles):
        assert status['mid_turn']
        assert np.linalg.norm(position - middle) < 0.5
    assert [status['line'] for _, status in stops] == [1, 2]   # still counted on the line just finished


def test_line_start_stops_unchanged_without_wait_mid_turn(navigator):
    navigator.settings['wait_mid_turn'] = False
    stops, final = drive(navigator)
    assert final == 'COMPLETE'
    assert len(stops) == 2
    assert all(not status['mid_turn'] for _, status in stops)
    assert [status['line'] for _, status in stops] == [2, 3]   # at the starts of lines 2 and 3, as before
