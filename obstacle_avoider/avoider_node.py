"""ROS 2 node: subscribes to /scan (LaserScan), publishes /cmd_vel (Twist)."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .logic import AvoidParams, compute_command_with_memory


class ObstacleAvoider(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_avoider")
        self.declare_parameter("stop_distance", 0.5)
        self.declare_parameter("slow_distance", 1.0)
        self.declare_parameter("max_linear", 0.3)
        self.declare_parameter("max_angular", 1.0)
        self._turn_dir = 0.0
        self._pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.declare_parameter("scan_timeout", 0.5)  # seconds without a scan before we stop the robot
        # Lidar drivers publish with best-effort QoS; the sensor-data profile matches them.
        self._sub = self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self._last_scan = self.get_clock().now()
        self.create_timer(0.1, self._watchdog)
        self.get_logger().info("obstacle_avoider started")

    def _params(self) -> AvoidParams:
        g = self.get_parameter
        return AvoidParams(
            stop_distance=g("stop_distance").value,
            slow_distance=g("slow_distance").value,
            max_linear=g("max_linear").value,
            max_angular=g("max_angular").value,
        )

    def _watchdog(self) -> None:
        """Safety: if the lidar goes silent, command zero velocity."""
        age = (self.get_clock().now() - self._last_scan).nanoseconds / 1e9
        if age > self.get_parameter("scan_timeout").value:
            self._pub.publish(Twist())

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_scan = self.get_clock().now()
        linear, angular, self._turn_dir = compute_command_with_memory(
            msg.ranges, msg.angle_min, msg.angle_increment, self._params(), self._turn_dir)
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self._pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
