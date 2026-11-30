# (sourced by env_robot.sh / env_robot_wifi.sh) ROS 2 + the aimdk_msgs built by scripts/setup_env.sh (ros_ws/install).
#   1. conda env "x2_teleop" (RoboStack ROS 2 Humble) — the supported setup
#   2. a system ROS 2 Humble, if the conda env is not active
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -n "$CONDA_PREFIX" ] && [ -x "$CONDA_PREFIX/bin/ros2" ]; then
  :
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "[env] no ROS 2 found: conda activate x2_teleop (environment.yml) or install ROS 2 Humble" >&2
  return 1 2>/dev/null || exit 1
fi
if [ -f "$_HERE/../ros_ws/install/setup.bash" ]; then
  source "$_HERE/../ros_ws/install/setup.bash"
else
  echo "[env] ros_ws/install not found — build aimdk_msgs once: scripts/setup_env.sh" >&2
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
