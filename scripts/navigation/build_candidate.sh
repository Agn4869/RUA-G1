#!/usr/bin/env bash
# Run from a clean Linux terminal after sourcing the existing ROS installation.
set -eo pipefail
: "${ROS_DISTRO:?source the existing ROS environment first}"
src=$(realpath "${1:?path to pinned HoloAgent checkout}")
sha=4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272
test "$(git -c safe.directory="$src" -C "$src" rev-parse HEAD)" = "$sha" || exit 2
ws=$(mktemp -d /tmp/rua-p0.XXXXXXXX)
echo "candidate=$ws ROS=$ROS_DISTRO arch=$(uname -m) upstream=$sha"
cd "$ws"
mkdir src
for pkg in robots/unitree/src/robot_odom agentic_robot/core/src/fast_livo \
    agentic_robot/thirdparty/src/rpg_vikit-ros2/{vikit_common,vikit_ros}; do
    cp -R "$src/$pkg" src/
done
for dep in unitree_go livox_ros_driver2 pcl_conversions pcl_msgs cv_bridge tf2_sensor_msgs; do
    ros2 pkg prefix "$dep" || echo "missing: $dep"
done
colcon build --executor sequential --continue-on-error --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
