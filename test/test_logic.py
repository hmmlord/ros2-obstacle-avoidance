from math import inf, pi

from obstacle_avoider.logic import AvoidParams, compute_command

N = 181                       # one reading per degree, -90..+90
ANGLE_MIN = -pi / 2
ANGLE_INC = pi / 180


def scan(default=5.0, **zones):
    """Build a fake scan. zones: front/left/right distances in metres."""
    ranges = [default] * N
    for i in range(N):
        deg = i - 90
        if "front" in zones and -30 <= deg <= 30:
            ranges[i] = zones["front"]
        elif "left" in zones and 30 < deg <= 90:
            ranges[i] = zones["left"]
        elif "right" in zones and -90 <= deg < -30:
            ranges[i] = zones["right"]
    return ranges


def test_clear_path_drives_forward():
    lin, ang = compute_command(scan(), ANGLE_MIN, ANGLE_INC)
    assert lin == AvoidParams().max_linear and ang == 0.0


def test_slows_down_near_obstacle():
    lin, ang = compute_command(scan(front=0.75), ANGLE_MIN, ANGLE_INC)
    assert 0.0 < lin < AvoidParams().max_linear and ang == 0.0


def test_stops_and_turns_left_when_left_is_freer():
    lin, ang = compute_command(scan(front=0.3, left=3.0, right=0.6), ANGLE_MIN, ANGLE_INC)
    assert lin == 0.0 and ang > 0


def test_stops_and_turns_right_when_right_is_freer():
    lin, ang = compute_command(scan(front=0.3, left=0.6, right=3.0), ANGLE_MIN, ANGLE_INC)
    assert lin == 0.0 and ang < 0


def test_ignores_invalid_readings():
    ranges = scan()
    ranges[90] = inf
    ranges[91] = float("nan")
    ranges[92] = 0.0
    lin, _ = compute_command(ranges, ANGLE_MIN, ANGLE_INC)
    assert lin == AvoidParams().max_linear
