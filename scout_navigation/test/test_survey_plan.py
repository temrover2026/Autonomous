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
                                'anchored': True}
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
