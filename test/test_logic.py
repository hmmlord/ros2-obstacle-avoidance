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


def test_keeps_turning_until_path_is_clear():
    from obstacle_avoider.logic import compute_command_with_memory
    inc = pi / 180
    wall = [0.45] * 360                       # blocked everywhere -> starts turning
    lin, ang, d = compute_command_with_memory(wall, -pi, inc)
    assert lin == 0.0 and ang != 0.0 and d != 0.0
    marginal = [0.6] * 360                    # just above stop distance, below slow distance
    lin, ang, d2 = compute_command_with_memory(marginal, -pi, inc, turn_dir=d)
    assert lin == 0.0 and ang != 0.0 and d2 == d   # still turning, no creeping forward
    clear = [3.0] * 360
    lin, ang, d3 = compute_command_with_memory(clear, -pi, inc, turn_dir=d2)
    assert lin > 0.0 and ang == 0.0 and d3 == 0.0  # clear again -> drive


def test_handles_lidar_that_scans_zero_to_two_pi():
    # Same wall straight ahead, but described with angles 0..2*pi (common on real lidars)
    inc = pi / 180
    ranges = [3.0] * 360
    for deg in list(range(0, 20)) + list(range(340, 360)):   # +/- 20 degrees around front
        ranges[deg] = 0.4
    lin, ang = compute_command(ranges, 0.0, inc)
    assert lin == 0.0 and ang != 0.0
