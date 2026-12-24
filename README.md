# ROS 2 Obstacle Avoider

A small ROS 2 (Python / `rclpy`) package that makes a differential-drive robot avoid obstacles using a 2D laser scanner.

The node subscribes to `/scan` (`sensor_msgs/LaserScan`) and publishes velocity commands on `/cmd_vel` (`geometry_msgs/Twist`).

## How it works

| Situation in front of the robot (±30°) | Behaviour |
|---|---|
| Nothing within `slow_distance` (1.0 m) | Drive forward at `max_linear` |
| Obstacle between `stop_distance` and `slow_distance` | Slow down proportionally |
| Obstacle closer than `stop_distance` (0.5 m) | Stop and rotate towards the side with more free space |

Invalid readings (`inf`, `NaN`, `0`) are ignored.

The decision logic lives in [`obstacle_avoider/logic.py`](obstacle_avoider/logic.py) as a pure Python function with no ROS dependency, so it is unit-tested without a robot. [`avoider_node.py`](obstacle_avoider/avoider_node.py) is a thin ROS 2 wrapper around it.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `stop_distance` | 0.5 | metres, stop and turn below this |
| `slow_distance` | 1.0 | metres, start slowing below this |
| `max_linear` | 0.3 | m/s |
| `max_angular` | 1.0 | rad/s |

## Build and run

Requires ROS 2 (Humble or newer) on Linux.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/hmmlord/ros2-obstacle-avoidance.git
cd ~/ros2_ws && colcon build --packages-select obstacle_avoider
source install/setup.bash
ros2 launch obstacle_avoider avoider.launch.py
```

To try it in simulation, run it alongside a TurtleBot3 Gazebo world:

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# in another terminal
ros2 launch obstacle_avoider avoider.launch.py
```

## Tests

```bash
pip install pytest
python -m pytest
```

The tests cover the clear path, slowing down, turning left or right depending on free space, and invalid sensor readings.

## Status and next steps

- Decision logic: unit-tested (5 tests passing).
- ROS 2 node and launch file: written against the standard `rclpy` API; run it in Gazebo as shown above.
- Ideas: smoothing the velocity commands, a wall-following mode, and an RViz visualisation of the chosen sector.
