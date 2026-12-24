"""Tiny 2D simulator for testing the avoider without Gazebo or a robot.

Simulates a differential-drive robot in a walled room with box obstacles. It subscribes to
`cmd_vel`, publishes a 360-ray `scan` (LaserScan), and records the path, the closest approach to
any obstacle and collisions. After `duration` seconds it writes a result JSON and an SVG map.
"""
import json
from math import cos, hypot, pi, sin

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

ROBOT_RADIUS = 0.15
RAYS = 360
RANGE_MAX = 3.5
RATE_HZ = 20.0


def _box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


def default_world():
    segs = _box(0, 0, 10, 10)                       # outer walls
    for b in [(3, 3, 4.2, 4.2), (6, 5, 7.5, 6), (2, 7, 3, 9), (7, 1.5, 8.5, 2.5)]:
        segs += _box(*b)                            # box obstacles
    return segs


def ray_distance(px, py, angle, segments):
    dx, dy = cos(angle), sin(angle)
    best = RANGE_MAX
    for (x1, y1), (x2, y2) in segments:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / denom
        u = ((x1 - px) * dy - (y1 - py) * dx) / denom
        if t > 0 and 0 <= u <= 1 and t < best:
            best = t
    return best


def point_segment_distance(px, py, seg):
    (x1, y1), (x2, y2) = seg
    ex, ey = x2 - x1, y2 - y1
    L2 = ex * ex + ey * ey
    t = 0 if L2 == 0 else max(0, min(1, ((px - x1) * ex + (py - y1) * ey) / L2))
    return hypot(px - (x1 + t * ex), py - (y1 + t * ey))


class SimWorld(Node):
    def __init__(self):
        super().__init__("sim_world")
        self.declare_parameter("duration", 60.0)
        self.declare_parameter("result_path", "sim_result.json")
        self.declare_parameter("svg_path", "sim_path.svg")
        self.segments = default_world()
        self.x, self.y, self.th = 1.0, 1.0, 0.0
        self.v = self.w = 0.0
        self.path = [(self.x, self.y)]
        self.distance = 0.0
        self.min_clearance = float("inf")
        self.collisions = 0
        self.elapsed = 0.0
        self.done = False
        self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _on_cmd(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z

    def _tick(self):
        dt = 1.0 / RATE_HZ
        nx = self.x + self.v * cos(self.th) * dt
        ny = self.y + self.v * sin(self.th) * dt
        clearance = min(point_segment_distance(nx, ny, s) for s in self.segments) - ROBOT_RADIUS
        if clearance < 0:
            self.collisions += 1          # blocked: stay in place
        else:
            self.distance += hypot(nx - self.x, ny - self.y)
            self.x, self.y = nx, ny
        self.th = (self.th + self.w * dt + pi) % (2 * pi) - pi
        self.min_clearance = min(self.min_clearance, max(clearance, 0.0))
        self.path.append((self.x, self.y))

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_scan"
        scan.angle_min, scan.angle_max = -pi, pi
        scan.angle_increment = 2 * pi / RAYS
        scan.range_min, scan.range_max = 0.05, RANGE_MAX
        scan.ranges = [ray_distance(self.x, self.y, self.th + scan.angle_min + i * scan.angle_increment,
                                    self.segments) for i in range(RAYS)]
        self.scan_pub.publish(scan)

        self.elapsed += dt
        if self.elapsed >= self.get_parameter("duration").value and not self.done:
            self.done = True
            self._finish()

    def _finish(self):
        result = {"duration_s": round(self.elapsed, 1), "distance_m": round(self.distance, 2),
                  "min_clearance_m": round(self.min_clearance, 3), "collisions": self.collisions}
        with open(self.get_parameter("result_path").value, "w") as f:
            json.dump(result, f, indent=2)
        pts = " ".join(f"{x * 50:.1f},{500 - y * 50:.1f}" for x, y in self.path[::4])
        rects = "".join(f'<line x1="{a[0]*50}" y1="{500-a[1]*50}" x2="{b[0]*50}" y2="{500-b[1]*50}" '
                        f'stroke="#222" stroke-width="3"/>' for a, b in self.segments)
        with open(self.get_parameter("svg_path").value, "w") as f:
            f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="500" height="500">'
                    f'<rect width="500" height="500" fill="#f8f9fb"/>{rects}'
                    f'<polyline points="{pts}" fill="none" stroke="#e03131" stroke-width="2"/></svg>')
        self.get_logger().info(f"simulation finished: {result}")
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = SimWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
