# ROS 2 lab: state estimation with KF and EKF

The lab packages:

| Package | What it is |
|---|---|
| [`estimation_core`](src/estimation_core) | Filters (linear KF, unicycle EKF) and the `kf` / `ekf` nodes. Used by the turtlesim lab. |
| [`turtle_estimation`](src/turtle_estimation) | turtlesim lab: virtual noisy sensors, figure-eight pilot, live matplotlib view of the paths. Lecture notes: [LECTURE.md](src/turtle_estimation/LECTURE.md). |
| [`limo_estimation`](src/limo_estimation) | AgileX LIMO: wheel odometry corrected with a wall observed by 2D LiDAR, with RViz. See its [README](src/limo_estimation/README.md). |

The turtlesim lab uses these topics:

| Topic | Type | Content |
|---|---|---|
| `/sensors/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | measured (v, ω): prediction input |
| `/sensors/pose` | `geometry_msgs/PoseWithCovarianceStamped` | absolute pose fix (x, y, yaw): correction |
| `/sensors/odometry` | `nav_msgs/Odometry` | dead reckoning, for comparison |
| `/kf/odometry`, `/ekf/odometry` | `nav_msgs/Odometry` | estimates with covariance |

## Build

```bash
source /opt/ros/$ROS_DISTRO/setup.bash      # humble or jazzy
cd ~/corso_ssr/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Dependencies include `ros-$ROS_DISTRO-turtlesim` and `python3-numpy`. After moving or renaming Python files, delete
`build/<package>` and `install/<package>` and rebuild.

## turtlesim lab

Two lectures, one launch file each:

```bash
ros2 launch turtle_estimation linear_dynamics.launch.py   # linear KF, turtle on a straight line
ros2 launch turtle_estimation nonlinear_dynamics.launch.py   # EKF, turtle on a figure eight
```

| | Pilot | Estimator | Trails |
|---|---|---|---|
| lecture 1 | `straight_line` (open loop): back and forth, no turning (double integrator) | `kf` | yellow = dead reckoning, green = KF |
| lecture 2 | `figure_eight` (open loop) | `ekf` | yellow = dead reckoning, green = EKF |

The `tracer` node opens a live matplotlib window: true path (blue), measurements (orange dots), dead reckoning (yellow, dashed), estimate (green).
Launch arguments: `pilot:=false` (drive it yourself with
`ros2 run turtlesim turtle_teleop_key`), `plots:=false` (no plots on Ctrl+C). Parameters: [src/turtle_estimation/config/params.yaml](src/turtle_estimation/config/params.yaml).

## LIMO

```bash
ros2 launch limo_estimation wall_ekf.launch.py
```

EKF with wheel odometry and a side wall seen by the LiDAR. The LIMO bringup must provide `/odom` and `/scan`: see [src/limo_estimation/README.md](src/limo_estimation/README.md).
