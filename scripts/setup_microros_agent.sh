#!/usr/bin/env bash
# Builds the micro-ROS agent (ROS 2 Jazzy) into the workspace that contains this package.
# Usage: ./scripts/setup_microros_agent.sh   (from anywhere)
set -euo pipefail
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WS="$(cd "$PKG_DIR/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
mkdir -p "$WS/src/uros"
cd "$WS/src/uros"
[ -d micro-ROS-Agent ] || git clone -b jazzy https://github.com/micro-ROS/micro-ROS-Agent.git
[ -d micro_ros_msgs ]  || git clone -b jazzy https://github.com/micro-ROS/micro_ros_msgs.git
cd "$WS"
colcon build --packages-up-to micro_ros_agent --cmake-args -DUAGENT_BUILD_EXECUTABLE=OFF
echo "Done. Run: source $WS/install/setup.bash && ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0"
