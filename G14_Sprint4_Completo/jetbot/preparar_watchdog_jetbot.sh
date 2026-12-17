#!/usr/bin/env bash
# Ejecutar en el JetBot. Compila en un directorio nuevo sin tocar el driver activo.
set -eo pipefail
base=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source_dir=${1:-"$HOME/ros2_ws/jetbot_pro_ros2"}
dest=${2:-"$HOME/ros2_ws/g14_ibvs_watchdog_300ms"}
[[ -f "$source_dir/src/jetbot.cpp" && -f "$source_dir/include/jetbot_pro_ros2/jetbot.hpp" ]]
mkdir -- "$dest"
stage="$dest/src/jetbot_pro_ros2"
mkdir -p -- "$stage/src"
cp -r -- "$source_dir"/{CMakeLists.txt,package.xml,include,launch,config,param} "$stage/"
cp -- "$source_dir"/src/{jetbot.cpp,teleop_joy.cpp} "$stage/src/"
sed -i 's/\r$//' "$stage/src/jetbot.cpp" "$stage/include/jetbot_pro_ros2/jetbot.hpp"
patch --batch --forward --fuzz=0 -p1 -d "$stage" < "$base/watchdog_jetbot.patch"
source /opt/ros/humble/setup.bash
cd -- "$dest"
colcon build --base-paths src --packages-select jetbot_pro_ros2 --cmake-args -DBUILD_TESTING=OFF
source "$dest/install/setup.bash"
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0
ros2 launch "$base/jetbot_g14.launch.py" --show-args
