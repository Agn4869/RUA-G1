#!/usr/bin/env bash
# Build official message definitions for offline rosbag2 decoding only.
set -eo pipefail
: "${ROS_DISTRO:?source ROS first}"
src=$(realpath "${1:?path to Livox-SDK/livox_ros_driver2}")
sha=21445540f0d100dc86a7e6df312dd70bbdb4afdf
test "$(git -c safe.directory="$src" -C "$src" rev-parse HEAD)" = "$sha"
ws=$(mktemp -d /var/tmp/rua-interfaces.XXXXXXXX)
echo "Offline interfaces only: $ws"
cd "$ws"
mkdir -p src/livox_ros_driver2/msg
cd src/livox_ros_driver2
for file in CustomMsg CustomPoint; do
    git -c safe.directory="$src" -C "$src" show "$sha:msg/$file.msg" > "msg/$file.msg"
done
cat > package.xml <<'XML'
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.0</version>
  <description>Offline message definitions only. No Livox driver.</description>
  <maintainer email="offline@example.invalid">Local build</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomPoint.msg" "msg/CustomMsg.msg" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
cd "$ws"
colcon build --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
python3 -B -c 'from livox_ros_driver2.msg import CustomMsg,CustomPoint; print(CustomPoint.get_fields_and_field_types())'
