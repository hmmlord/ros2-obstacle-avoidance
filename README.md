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
| `scan_timeout` | 0.5 | seconds without a scan before the node publishes zero velocity |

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

## Built-in 2D simulator (no Gazebo needed)

`sim_world` is a small simulator node: a differential-drive robot in a 10 m x 10 m room with four box obstacles. It publishes a 360-ray `LaserScan` on `/scan`, listens to `/cmd_vel`, and after 60 s writes a result file and a path map.

```bash
ros2 launch obstacle_avoider sim.launch.py   # press Ctrl+C if it doesn't exit by itself after ~60 s
```

Result of a real run with ROS 2 Humble (RoboStack, Ubuntu 26.04 on WSL 2), see [`docs/simulation_result.json`](docs/simulation_result.json) and [`docs/simulation_path.svg`](docs/simulation_path.svg):

| Metric | Value |
|---|---|
| Duration | 60 s |
| Distance driven | 16.6 m |
| Collisions | 0 |
| Closest approach to an obstacle (robot edge) | 0.35 m |

The same node was also run on a TurtleBot3 in Gazebo (see Status below).

The simulator found two real bugs in my first version, both fixed: the robot slowed asymptotically and parked next to a wall (fixed with a minimum creep speed), and it only turned until the path was *barely* clear and then dithered (fixed by turning until the path is clear, with memory of the turn direction).

## Before running on a real robot

This has been tested in the built-in simulator only, not on hardware. Do these steps in order:

1. **Wheels off the ground** (robot on a stand) for the first run. Check the wheels turn the right way.
2. **Remap topics** to your robot's: `ros2 run obstacle_avoider avoider --ros-args -r scan:=/your_lidar/scan -r cmd_vel:=/your_base/cmd_vel`.
3. **Check the lidar**: `ros2 topic echo /scan --once`. Make sure the "front" of the lidar points forward (angle 0 = front). If it is mounted rotated, fix the sensor frame or the launch file.
4. **Start slow**: `--ros-args -p max_linear:=0.1 -p max_angular:=0.5` and raise the values gradually.
5. **Keep a hardware emergency stop** within reach and test in an open area with a spotter.
6. The node publishes zero velocity if no scan arrives for `scan_timeout` seconds (default 0.5 s). Test that by unplugging the lidar with the robot on a stand.
7. If your base needs `TwistStamped` (newer ROS 2 distributions for some controllers), the message type must be changed.

Safety-related behaviour already in the node:
- Subscribes with the sensor-data QoS (lidar drivers publish best-effort).
- Works with lidars that scan 0 to 2*pi as well as -pi to pi.
- Stops if the lidar goes silent.

## Limitations

The node is deliberately simple. Know these before relying on it:

- **It only looks ahead to decide whether to drive.** Readings outside ±30° are used to pick a turn direction, not to slow down. An obstacle 0.2 m away at 40° does not change the command if the front sector is clear.
- **No valid reading means "clear".** `inf`, `NaN` and `0` are dropped, so if every reading in the front sector is invalid the robot drives at `max_linear`. This matters if your lidar reports objects closer than its minimum range as `0` or `inf`.
- **It can spin forever in tight spaces.** Once turning, it keeps turning until nothing in the front sector is closer than `slow_distance`. Where every direction has something within that distance, it never drives off.
- **Keep `stop_distance` below `slow_distance`.** This is not validated. With `stop_distance` 0.8 and `slow_distance` 0.5, an obstacle at 0.6 m is ignored and the robot drives at full speed.
- **No stop command on shutdown.** The watchdog only covers a silent lidar while the node is running. If the node is killed or stopped with Ctrl+C, whether the robot keeps moving depends on the base controller's own command timeout.
- **No goal or map.** It avoids obstacles; it does not navigate anywhere.

## Status and next steps

- Decision logic: unit-tested (7 tests passing).
- ROS 2 node and launch files: run against the built-in simulator with real ROS 2 nodes (see above).
- Gazebo/TurtleBot3: ran it in headless Gazebo Classic 11 with a TurtleBot3 burger (ROS 2 Humble on Ubuntu 22.04, WSL 2). Over 90 s: 11.15 m driven, 418 lidar scans received, closest lidar reading 0.24 m (no contact). Raw numbers in [`docs/gazebo_result.json`](docs/gazebo_result.json). A single 90 s run in one world, so it shows the node works with a simulated robot, not that it is robust everywhere.
- Not yet done: a physical robot test.
- Ideas: smoothing the velocity commands, a wall-following mode, an RViz visualisation of the chosen sector.
