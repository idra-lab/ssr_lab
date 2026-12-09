# limo_estimation

Compare wheel odometry with LiDAR-corrected odometry on the AgileX LIMO.
The launch file starts the `lidar_wall_odometry` executable, collects both
trajectories, and optionally opens RViz.

## Build and run

From the repository root, with the ROS 2 underlay sourced:

```bash
cd ros2_ws
colcon build --symlink-install --packages-up-to limo_estimation
source install/setup.bash
```

Start the LIMO bringup with the wheel odometry and LiDAR drivers. It must
publish `/odom`, `/scan` and the transform from the scan frame to the
odometry child frame (typically `laser_frame` to `base_link`). RViz also
needs the odometry-to-base transform to display the wall marker.

```bash
ros2 launch limo_estimation limo.launch.py
ros2 launch limo_estimation limo.launch.py rviz:=false
```

Start where the scanner sees a straight, stationary wall. The filter
defines the reference from the first valid fit and predicts from wheel
odometry increments. Subsequent wall fits correct heading and position
perpendicular to the wall. Position along the wall is unobservable from
this measurement alone. When the wall is unavailable, the filter continues
predicting from wheel odometry.

| Topic | Content |
|---|---|
| `/odom` | Raw wheel odometry |
| `/odom_corrected` | Wall-corrected odometry with covariance |
| `/paths/odometry` | Raw trajectory in red |
| `/paths/corrected` | Corrected trajectory in green |
| `/lidar_wall_marker` | Fitted wall segment in the robot base frame |

In RViz, set **Fixed Frame** to the frame in `/odom.header.frame_id` if it
differs from `odom`.

Use `params:=/path/to/limo_params.yaml` to override the
[default parameters](config/limo_params.yaml). The node's periodic status
reports show accepted updates, missing or rejected wall fits, timestamp
mismatches and TF lookup errors.

To run only the correction node, use:

```bash
ros2 run limo_estimation lidar_wall_odometry
```

The corrected covariance is relative to the reference wall. Increase
`odom_xy_noise` or `odom_yaw_noise` to give the LiDAR more weight. Increase
`lidar_distance_std` or `lidar_yaw_std` to give the odometry prediction more
weight on the corresponding measurement. Set `status_period` to control how
often the node reports diagnostics, or to `0.0` to disable those reports.

The wall marker expires after half a second without a valid fit.
`marker_extension` controls how far the marker extends beyond the fitted
inliers on each side. Set it to `0.0` to draw just the measured segment.
