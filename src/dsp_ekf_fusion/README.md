# dsp_ekf_fusion

Minimal ROS 2 EKF baseline for TurtleBot 4 navigation.

## What it does
- Subscribes to `/odom`, `/imu`, and `/scan`
- Runs a baseline EKF for pose `[x, y, theta]`
- Publishes `/ekf_pose`, `/ekf_path`, and `/ekf_debug_pose`

## Run
```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch dsp_ekf_fusion ekf_fusion.launch.py
```

## Notes
- This is a baseline implementation to get the project running quickly.
- LiDAR map matching and adaptive noise estimation are left as the next step.
