#!/usr/bin/env bash
# Chạy mô phỏng TurtleBot4 + EKF + A* + DWA trong Gazebo.
# Dùng: ./run_sim.sh            (mặc định gui:=true)
#       ./run_sim.sh gui:=false (thêm tham số launch tuỳ ý)

# 1. Dọn các node / Gazebo còn sót từ lần chạy trước
pkill -INT -f "ros2 launch" 2>/dev/null; sleep 2
pkill -9 -f -- "--ros-args" 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f rviz2 2>/dev/null
sleep 1

# 2. Môi trường ROS cho mô phỏng: dùng FastDDS (mặc định của TurtleBot4/ROS Jazzy).
#    KHÔNG dùng CycloneDDS/Zenoh ở đây vì CycloneDDS giới hạn số node
#    -> robot/RViz/các node A*, DWA bị chết khi launch (~50 node).
source /opt/ros/jazzy/setup.bash
unset CYCLONEDDS_URI
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
ros2 daemon stop >/dev/null 2>&1

# Render Gazebo + RViz bằng card NVIDIA (RTX 3050). Nếu để card Intel thì
# gpu_lidar trả về toàn giá trị 0.164 m -> /scan sai -> SLAM không vẽ được map.
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia

cd "$(dirname "$0")"
source install/setup.bash

# 3. Launch
#    World mặc định 'maze' của TurtleBot4 KHÔNG có plugin gz-sim-imu-system -> /imu không có dữ liệu.
#    Dùng world 'imu' (= maze + plugin IMU) trong src/dsp_ekf_fusion/worlds/.
#    Gazebo tìm file world theo thư mục hiện hành, nên cd vào đó trước khi launch.
cd src/dsp_ekf_fusion/worlds
if [ $# -eq 0 ]; then set -- gui:=true; fi
ros2 launch dsp_ekf_fusion ekf_fusion.launch.py world:=imu "$@"
