"""Dashboard test lines, nothing recorded before Start, and the chassis yaw rate standing in for a lost IMU."""
import json

import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from scout_navigation.survey_navigator import SurveyNavigator


@pytest.fixture
def navigator():
    initialised_here = not rclpy.ok()
    if initialised_here:
        rclpy.init()
    node = SurveyNavigator()
    node.settings.update({'grid_width': 10.0, 'grid_length': 30.0, 'line_spacing': -5.0, 'turn_radius': 2.5,
                          'headland': 5.0, 'grid_bearing': 0.0, 'anchor_to_origin': True})
    node.start_survey(np.array([-0.3, 0.0]))
    node.mode = 'idle'                                   # start_mode idle, as survey.yaml sets on the rover
    yield node
    node.destroy_node()
    if initialised_here:
        rclpy.shutdown()


def plan(**values):
    return String(data=json.dumps({'lines': 4, 'length': 20, 'spacing': 3, 'side': 'left', 'headland': 2, **values}))


def test_test_lines_lay_out_a_new_grid_on_the_same_corner(navigator):
    assert navigator.plan()['lines'] == 3
    navigator.on_plan(plan())
    assert navigator.plan() == {'lines': 4, 'length': 20.0, 'spacing': 3.0, 'side': 'left', 'headland': 2.0,
                                'anchored': True, 'custom': True, 'site': ''}
    lines = navigator.grid_survey_lines()
    assert len(lines) == 4
    assert np.allclose(lines[0][0], [0.0, 0.0]) and np.allclose(lines[0][1], [20.0, 0.0])   # same corner
    assert np.allclose(lines[1][0], [20.0, 3.0])                                             # 3 m to the left
    assert navigator.mode == 'idle' and navigator.step_index == 0 and not navigator.survey_started


def test_test_lines_refused_while_surveying_or_out_of_range(navigator):
    navigator.mode = 'autonomous'
    navigator.on_plan(plan())
    assert navigator.plan()['lines'] == 3
    navigator.mode = 'idle'
    navigator.on_plan(plan(spacing=0.1))
    navigator.on_plan(String(data='not json'))
    assert navigator.plan()['lines'] == 3


def test_route_starts_at_start(navigator):
    navigator.estimator.state[:2] = [5.0, 1.0]          # carried somewhere before Start
    navigator.record_route()
    assert navigator.route == []
    navigator.on_mode(String(data='autonomous'))
    assert navigator.survey_started
    navigator.record_route()
    assert navigator.route == [(5.0, 1.0)]
    navigator.on_mode(String(data='idle'))               # paused
    navigator.on_plan(plan())                            # a new layout waits for a new Start
    assert not navigator.survey_started and navigator.route == []


def odometry(yaw_rate):
    message = Odometry()
    message.twist.twist.linear.x = 0.5
    message.twist.twist.angular.z = yaw_rate
    return message


def imu(yaw_rate):
    message = Imu()
    message.angular_velocity.z = yaw_rate
    message.orientation.w = 1.0
    return message


def test_chassis_yaw_rate_stands_in_without_the_imu(navigator):
    navigator.on_odometry(odometry(0.2))                 # no IMU yet
    assert navigator.yaw_rate == pytest.approx(0.2)
    navigator.on_imu(imu(0.1))
    navigator.on_odometry(odometry(0.2))                 # IMU fresh: its rate is kept
    assert navigator.yaw_rate == pytest.approx(0.1)
    navigator.imu_at = navigator.get_clock().now() - Duration(seconds=2.0)   # IMU stopped
    navigator.on_odometry(odometry(0.3))
    assert navigator.yaw_rate == pytest.approx(0.3)


def site_navigator(tmp_path, site='/sites/south_lawn_north.yaml'):
    from rclpy.parameter import Parameter
    values = {'anchor_to_origin': True, 'grid_width': 10.0, 'grid_length': 30.0, 'line_spacing': -5.0,
              'headland': 8.5, 'turn_radius': 2.5, 'start_mode': 'idle',
              'plan_file': str(tmp_path / 'test_lines.json'), 'site_file': site}
    return SurveyNavigator(parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])


@pytest.fixture
def ros():
    initialised_here = not rclpy.ok()
    if initialised_here:
        rclpy.init()
    yield
    if initialised_here:
        rclpy.shutdown()


def test_anchored_grid_is_laid_out_before_any_fix(ros, tmp_path):
    node = site_navigator(tmp_path)
    assert not node.has_fix and len(node.grid_survey_lines()) == 3 and node.mission
    node.on_plan(plan())                                 # the preview has no GNSS: still laid out
    assert len(node.grid_survey_lines()) == 4
    node.destroy_node()


def test_saved_test_lines_return_at_the_next_start_with_the_same_site(ros, tmp_path):
    first = site_navigator(tmp_path)
    first.on_plan(plan())
    first.destroy_node()
    again = site_navigator(tmp_path)
    assert again.plan()['lines'] == 4 and again.plan()['custom'] and again.plan()['site'] == 'south_lawn_north.yaml'
    other = site_navigator(tmp_path, site='/sites/royal_park.yaml')
    assert other.plan()['lines'] == 3 and not other.plan()['custom']
    other.destroy_node()
    again.on_plan(String(data=json.dumps({'reset': True})))
    assert again.plan()['lines'] == 3 and not again.plan()['custom'] and len(again.grid_survey_lines()) == 3
    again.destroy_node()
    fresh = site_navigator(tmp_path)
    assert fresh.plan()['lines'] == 3
    fresh.destroy_node()


def test_an_imu_that_does_not_turn_with_the_rover_is_set_aside(navigator):
    """The IMU on the bench reads zero while the chassis spins (seen 9 Dec): the chassis yaw rate is used."""
    for step in range(30):                                # 1.5 s of the chassis turning, the IMU still
        navigator.on_imu(imu(0.0))
        navigator.on_odometry(odometry(-0.49))
        navigator.imu_disagree_since = navigator.imu_disagree_since and (
            navigator.imu_disagree_since - Duration(seconds=0.05))   # 50 ms per step without sleeping
    assert not navigator.imu_trusted and navigator.yaw_rate == pytest.approx(-0.49)
    navigator.on_imu(imu(-0.45))                          # mounted again: it turns with the chassis
    navigator.on_odometry(odometry(-0.49))
    assert navigator.imu_trusted
    navigator.on_imu(imu(-0.45))
    assert navigator.yaw_rate == pytest.approx(-0.45)
