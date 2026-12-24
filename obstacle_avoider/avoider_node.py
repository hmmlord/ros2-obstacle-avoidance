"""ROS 2 node: subscribes to /scan (LaserScan), publishes /cmd_vel (Twist)."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .logic import AvoidParams, compute_command


class ObstacleAvoider(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_avoider")
        self.declare_parameter("stop_distance", 0.5)
        self.declare_parameter("slow_distance", 1.0)
        self.declare_parameter("max_linear", 0.3)
        self.declare_parameter("max_angular", 1.0)
        self._pub = self.create_publisher(Twist, "cmd_vel", 10)
        self._sub = self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.get_logger().info("obstacle_avoider started")

    def _params(self) -> AvoidParams:
        g = self.get_parameter
        return AvoidParams(
            stop_distance=g("stop_distance").value,
            slow_distance=g("slow_distance").value,
            max_linear=g("max_linear").value,
            max_angular=g("max_angular").value,
        )

    def _on_scan(self, msg: LaserScan) -> None:
        linear, angular = compute_command(msg.ranges, msg.angle_min, msg.angle_increment,
                                          self._params())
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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
