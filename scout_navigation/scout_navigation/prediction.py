"""Predicted position: where the rover will be a few seconds ahead at its current speed and turn rate.

The same constant-speed, constant-turn-rate model as the dashboard (web/index.html, predictedPath), so the
logged projection matches what the operator saw on the map.
"""
import math


def predict(x, y, yaw, speed, yaw_rate, horizon, step=0.1):
    """Pose (x, y, yaw) after `horizon` seconds, integrated in `step` second steps (map frame, metres, rad)."""
    t = 0.0
    while t < horizon - 1e-9:
        dt = min(step, horizon - t)
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        yaw += yaw_rate * dt
        t += dt
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


def prediction_errors(times, xs, ys, predicted, horizon, tolerance=0.15):
    """For each prediction made at times[i], the distance to where the rover actually was horizon s later.

    predicted[i] is (px, py) or None. Returns a list of (index, error_m) for the predictions whose target
    time falls inside the recording, matched to the nearest logged sample within `tolerance` seconds.
    """
    out, j = [], 0
    for i, guess in enumerate(predicted):
        if guess is None:
            continue
        target = times[i] + horizon
        if target > times[-1] + 1e-6:          # the recording ended before this projection came due
            break
        while j < len(times) - 1 and times[j + 1] <= target:
            j += 1
        k = min((j, j + 1), key=lambda n: abs(times[n] - target) if n < len(times) else float('inf'))
        if k < len(times) and abs(times[k] - target) <= tolerance:
            out.append((i, math.hypot(xs[k] - guess[0], ys[k] - guess[1])))
    return out
