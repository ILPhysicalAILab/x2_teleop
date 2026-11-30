#!/usr/bin/env bash
# Start the operator GUI with the ROS environment sourced (robot domain 0 by default; the GUI switches
# domain / DDS profile per target itself).  Usage: scripts/gui.sh      (conda: run inside `conda activate x2_teleop`)
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -z "$CONDA_PREFIX" ] && [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ] && [ -d "$HOME/miniconda3/envs/x2_teleop" ]; then
  source "$HOME/miniconda3/etc/profile.d/conda.sh" && conda activate x2_teleop      # desktop launcher: no shell init
fi
source "$_HERE/env_robot.sh" >/dev/null 2>&1 || { echo "ROS environment not found (see README 설치)"; exit 1; }
cd "$_HERE/.." && exec python3 scripts/teleop_gui.py "$@"
