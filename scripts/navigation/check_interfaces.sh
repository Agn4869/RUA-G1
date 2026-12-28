#!/usr/bin/env bash
# Offline only. Do not source these overlays in a control/driver environment.
set -eo pipefail
: "${ROS_DISTRO:?source ROS first}"
root=$(cd "$(dirname "$0")/../.." && pwd)
livox=$(realpath "${1:?Livox checkout}")
unitree=$(realpath "${2:?unitree_ros2 checkout}")
holo=$(realpath "${3:?HoloAgent checkout}")
unit_sha=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
holo_sha=4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272
ws=$(mktemp -d /var/tmp/rua-offline.XXXXXXXX)
echo "Offline overlays: $ws"
cd "$ws"
mkdir src
git -c safe.directory="$unitree" -C "$unitree" archive "$unit_sha:cyclonedds_ws/src/unitree/unitree_go" msg | tar -x -C src
# Only SportModeState and the two required types, without Connext codegen.
mkdir -p src/unitree_go/msg
cp src/msg/{SportModeState,IMUState,TimeSpec}.msg src/unitree_go/msg/
git -c safe.directory="$unitree" -C "$unitree" show "$unit_sha:cyclonedds_ws/src/unitree/unitree_go/package.xml" > src/unitree_go/package.xml
cat > src/unitree_go/CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(unitree_go)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/IMUState.msg" "msg/TimeSpec.msg" "msg/SportModeState.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
git -c safe.directory="$holo" -C "$holo" archive "$holo_sha:robots/unitree/src" robot_odom | tar -x -C src
colcon build --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
cd "$root"
source scripts/navigation/build_livox_interfaces.sh "$livox"
cd "$root"
python3 -B -m unittest navigation.tests.ros_roundtrip -v
