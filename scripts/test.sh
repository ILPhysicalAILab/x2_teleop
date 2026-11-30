#!/usr/bin/env bash
# Run the unit tests (no robot needed):  scripts/test.sh [pytest args]
# Runs on an isolated ROS domain so nothing reaches a robot.  RoboStack's launch_testing pytest plugin is incompatible
# with recent pytest → plugin autoload off.
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_HERE/env_common.sh" >/dev/null 2>&1
export ROS_DOMAIN_ID=42
unset FASTRTPS_DEFAULT_PROFILES_FILE
cd "$_HERE/.." && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}" \
  X2_TELEOP_CONFIG_DIR="${X2_TELEOP_CONFIG_DIR:-$(mktemp -d)}" exec python3 -m pytest -q tests "$@"
