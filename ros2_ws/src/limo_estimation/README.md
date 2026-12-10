# limo_estimation

EKF on the AgileX LIMO: wheel odometry as input, a wall seen by the 2D LiDAR as
measurement. Same filter as the turtlesim lab (`estimation_core`).

## Build

From the repository root, with the ROS 2 underlay sourced:

```bash
cd ros2_ws
colcon build --symlink-install --packages-up-to limo_estimation
source install/setup.bash
```

Start the LIMO bringup first: it must publish `/odom` and `/scan` and listen on `/cmd_vel`.

## EKF task: wheel odometry + a side wall seen by the LiDAR

`wall_ekf.launch.py` repeats the EKF task of turtlesim on the real robot.
The LIMO drives open loop back and forth, parallel to a wall
(`s(t) = A sin(2πt/T)`, A = 0.5 m, T = 10 s, 3 cycles, then it stops).

- **Same EKF as turtlesim**: `limo_sensors` turns `/odom` and `/scan` into the
  `/sensors/*` topics of turtlesim, and the shared `ekf` node of `estimation_core`
  runs unchanged ([`UnicycleEKF`](../estimation_core/estimation_core/filters.py)).
- **Model**: state `[x, y, θ]` in the wall frame (x along the wall, origin at the
  start), input `(v, ω)` from the wheel odometry twist (`/sensors/velocity`).
- **Measurement** (`/sensors/pose`): a line fitted to the LiDAR points on the wall
  side gives the distance from the wall and its angle, i.e. `y` and `θ`. The update
  uses those two measurements. Correlations in the state covariance can also change `x`.
- **Observability**: nothing measures `x`, so σx grows forever while σy and σθ
  stay bounded. The plot shows only `y` and `θ`.
- **Reference**: there is no ground truth. In the plots, `y` and `θ` measured by
  the LiDAR at every scan (10 Hz) are the reference.

```bash
# Robot parallel to a wall (0.3–1.5 m away, left or right), 0.5 m of free space ahead and behind.
ros2 launch limo_estimation wall_ekf.launch.py              # Ctrl+C: stop and plots
ros2 launch limo_estimation wall_ekf.launch.py pilot:=false # drive it yourself
```

The plots open on **Ctrl+C**, also after the robot has stopped. They need a
display: run the launch on a computer in the same ROS network as the LIMO, or
use `plots:=false` on the robot and `ros2 run limo_estimation wall_plotter` on
the laptop. `wall_plotter.plot_file` also saves them as PNG. Parameters:
[config/wall_ekf.yaml](config/wall_ekf.yaml). The wall is the first one found
at start, on the left or on the right (the nearest if both). On Ctrl+C, and at the end of the cycles, the pilot sends a zero
velocity command.

The LiDAR scan is assumed standard ROS (x forward, angles counter-clockwise).
Check that the node logs the physical side of the wall at startup. If the scan's
positive x axis points backward, set `scan_yaw_offset: 3.141592653589793`. If
the scan angles increase clockwise, set `scan_mirrored: true`. The node applies
the mirror correction first, then the yaw offset.
