import math

from scout_navigation.prediction import predict, prediction_errors


def test_straight_line():
    x, y, yaw = predict(0.0, 0.0, 0.0, 1.0, 0.0, 3.0)
    assert abs(x - 3.0) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9


def test_quarter_circle_turn():
    # 1 m/s round a 2 m radius: a quarter circle takes pi s, ending near (2, 2) facing north
    x, y, yaw = predict(0.0, 0.0, 0.0, 1.0, 0.5, math.pi, step=0.001)
    assert math.hypot(x - 2.0, y - 2.0) < 0.01
    assert abs(yaw - math.pi / 2) < 1e-6


def test_prediction_errors_matches_horizon_later():
    times = [i * 0.1 for i in range(100)]
    xs = [t for t in times]                       # 1 m/s east
    ys = [0.0] * len(times)
    predicted = [(x + 3.0, 0.25) for x in xs]     # right distance, 0.25 m off to the side
    errors = prediction_errors(times, xs, ys, predicted, 3.0)
    assert len(errors) == 70                      # only the first 7 s have a sample 3 s later
    assert all(abs(e - 0.25) < 1e-6 for _, e in errors)


def test_prediction_errors_skips_missing():
    times = [0.0, 1.0, 2.0, 3.0]
    errors = prediction_errors(times, [0, 1, 2, 3], [0, 0, 0, 0], [None, None, None, None], 1.0)
    assert errors == []
