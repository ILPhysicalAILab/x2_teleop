# Source this for the REAL ROBOT:   source scripts/env_robot.sh
# ROS environment + this project's aimdk_msgs build, on the robot's DDS domain (0, Fast DDS).  The dev PC must be on the
# wired SDK network (10.0.1.2/24 → robot development unit 10.0.1.41) or use the Wi-Fi route (env_robot_wifi.sh / GUI).
#   conda (recommended): conda activate x2_teleop → ROS 2 is on the path; ros_ws/install (scripts/setup_env.sh) is added here.
#   without conda: a system ROS 2 Humble + the same ros_ws/install.
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_HERE/env_common.sh" || return 1
export ROS_DOMAIN_ID=0
echo "[env_robot] ROS_DOMAIN_ID=0 — commands go to the real X2. Remote controller = emergency stop."
