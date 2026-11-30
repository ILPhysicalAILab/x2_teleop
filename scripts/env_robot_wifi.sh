# Source this for the REAL ROBOT over Wi-Fi:   source scripts/env_robot_wifi.sh
# Same as env_robot.sh (ROS_DOMAIN_ID=0) plus the Fast DDS profile that names the robot's wired addresses as unicast discovery
# peers (x2_teleop/netcfg.py).  The robot's DDS only listens on its wired network (10.0.1.x), so the laptop must ROUTE that subnet
# through the robot's Wi-Fi address (the development unit forwards): this script checks the route and prints the one-time
# nmcli commands when it is missing (persistent, laptop only).  Robot address: X2_ROBOT_WIFI_IP=... (default from the config).
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_HERE/env_robot.sh"
export X2_ROBOT_WIFI_IP="${X2_ROBOT_WIFI_IP:-$(python3 "$_HERE/fastdds_profile.py" --default-wifi-ip)}"
[ -n "$X2_ROBOT_WIFI_IP" ] || { echo "[env_robot_wifi] set X2_ROBOT_WIFI_IP=<robot Wi-Fi address> (or network.default_wifi_ip in the config)" >&2; return 1 2>/dev/null; }
_PROFILE="${XDG_RUNTIME_DIR:-/tmp}/x2_teleop_fastdds_robot.xml"
python3 "$_HERE/fastdds_profile.py" --out "$_PROFILE" >/dev/null && export FASTRTPS_DEFAULT_PROFILES_FILE="$_PROFILE"
if ping -c 1 -W 1 "$X2_ROBOT_WIFI_IP" >/dev/null 2>&1; then
  echo "[env_robot_wifi] robot $X2_ROBOT_WIFI_IP answers; Fast DDS profile $_PROFILE"
else
  echo "[env_robot_wifi] WARNING: robot $X2_ROBOT_WIFI_IP does not answer ping — same Wi-Fi LAN? (X2_ROBOT_WIFI_IP=... to override)" >&2
fi
python3 "$_HERE/fastdds_profile.py" --check-route "$X2_ROBOT_WIFI_IP" || echo "[env_robot_wifi] add the route (or GUI → Add route), then re-source" >&2
