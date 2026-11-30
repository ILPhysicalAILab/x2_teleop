#!/usr/bin/env bash
# One-time setup inside the conda environment "x2_teleop" (environment.yml).  Nothing touches the system Python.
#
#   conda env create -f environment.yml && conda activate x2_teleop
#   scripts/setup_env.sh [--robot <host>] [--msgs-archive <tgz>] [--no-pybind]
#
#   1. aimdk_msgs  — the AgiBot interface files are fetched from the robot's development unit over ssh
#                    (default 10.0.1.41 on the cable; key authentication: ssh-copy-id agi@<host>) and built in ros_ws/.
#                    --msgs-archive <tgz> builds from a saved snapshot instead (a .tgz of the robot's share/aimdk_msgs/{msg,srv}).
#   2. PICO binding — xrobotoolkit_sdk from the git submodule third_party/XRoboToolkit-PC-Service-Pybind.
#   3. IK model     — assets/x2_ultra (shipped; rebuilt from the agibot_x2_urdf submodule if missing).
#   4. this package (editable install).
set -eo pipefail
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$_HERE/.." && pwd)"
ROBOT="${X2_ROBOT_HOST:-10.0.1.41}"
ARCHIVE=""
DO_PYBIND=1
while [ $# -gt 0 ]; do
  case "$1" in
    --robot) ROBOT="$2"; shift 2 ;;
    --msgs-archive) ARCHIVE="$2"; shift 2 ;;
    --no-pybind) DO_PYBIND=0; shift ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done

[ -n "$CONDA_PREFIX" ] && [ -x "$CONDA_PREFIX/bin/ros2" ] || {
  echo "activate the conda environment first:  conda env create -f environment.yml && conda activate x2_teleop" >&2; exit 1; }
echo "[setup_env] conda env: $CONDA_PREFIX  (python $(python --version 2>&1 | cut -d' ' -f2), ROS $ROS_DISTRO)"

# ---- 0) git submodules (PICO binding, public X2 model) ----------------------------------------------------------
if [ -d "$REPO/.git" ] || [ -f "$REPO/.git" ]; then
  if [ ! -f "$REPO/third_party/XRoboToolkit-PC-Service-Pybind/setup.py" ] || [ ! -f "$REPO/third_party/agibot_x2_urdf/LICENSE" ]; then
    echo "[setup_env] fetching git submodules (third_party/)"
    ( cd "$REPO" && git submodule update --init --recursive )
  fi
fi

# ---- 1) aimdk_msgs from the robot (or a snapshot) ----------------------------------------------------------------
if [ -n "$ARCHIVE" ]; then
  "$_HERE/fetch_robot_msgs.sh" --archive "$ARCHIVE"
else
  "$_HERE/fetch_robot_msgs.sh" --robot "$ROBOT" || {
    echo "[setup_env] could not fetch the interface files from $ROBOT." >&2
    echo "            robot on and reachable?  key installed (ssh-copy-id agi@$ROBOT)?  other address: --robot <host>" >&2
    echo "            without a robot: --msgs-archive <.tgz of the robot's share/aimdk_msgs/{msg,srv}>" >&2
    exit 1; }
fi
WS="$REPO/ros_ws"
echo "[setup_env] colcon build aimdk_msgs → $WS/install  (several minutes)"
( cd "$WS" && rm -rf build/aimdk_msgs install/aimdk_msgs && colcon build --packages-select aimdk_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -n 3 )
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
python -c "import aimdk_msgs.msg as m, aimdk_msgs.srv as s; m.UpperBodyCommandArray, m.McCommonState, s.SetMcAction, s.GetHandType; print('[setup_env] aimdk_msgs OK:', m.__file__)"

# ---- 2) PICO XRoboToolkit binding --------------------------------------------------------------------------------
PYBIND="$REPO/third_party/XRoboToolkit-PC-Service-Pybind"
if [ "$DO_PYBIND" = 1 ]; then
  if [ -f "$PYBIND/setup.py" ]; then
    # the binding links against the PC Service client library: take the one installed with the service, else the prebuilt copy
    SDK_LIB=""
    for cand in /opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so "$REPO/third_party/pxrea_sdk/linux_x86_64/libPXREARobotSDK.so"; do
      [ -f "$cand" ] && { SDK_LIB="$cand"; break; }
    done
    [ -n "$SDK_LIB" ] || { echo "[setup_env] libPXREARobotSDK.so not found (install the XRoboToolkit PC Service)" >&2; exit 1; }
    mkdir -p "$PYBIND/lib" && cp "$SDK_LIB" "$PYBIND/lib/libPXREARobotSDK.so"
    echo "[setup_env] building xrobotoolkit_sdk from $PYBIND (SDK lib: $SDK_LIB)"
    ( cd "$PYBIND" && pip install --no-build-isolation . 2>&1 | tail -n 2 )
    python -c "import xrobotoolkit_sdk; print('[setup_env] xrobotoolkit_sdk OK')"
  else
    echo "[setup_env] WARNING: $PYBIND is empty — git submodule update --init; skipping the PICO binding" >&2
  fi
fi

# ---- 3) IK model -------------------------------------------------------------------------------------------------
if [ ! -f "$REPO/assets/x2_ultra/x2_ultra_ik.xml" ]; then
  echo "[setup_env] building the IK model from third_party/agibot_x2_urdf"
  python "$_HERE/build_ik_model.py"
fi

# ---- 4) this package (editable) ----------------------------------------------------------------------------------
( cd "$REPO" && pip install --no-build-isolation --no-deps -e . 2>&1 | tail -n 1 )
echo "[setup_env] done.  Next:  scripts/test.sh  then  scripts/gui.sh"
