#!/usr/bin/env bash
# Fetch the AgiBot aimdk_msgs interface files from the robot's development unit (or from a saved archive) into
# ros_ws/src/aimdk_msgs, ready for colcon.  The files on the robot are the ones its firmware was built with, so the
# messages this package generates always match the robot in front of you.
#
#   scripts/fetch_robot_msgs.sh [--robot <host>] [--user agi] [--archive <tgz>]
#
#   --robot    development unit address (default 10.0.1.41 on the cable; over Wi-Fi the robot's Wi-Fi address works too).
#              ssh key authentication is required (ssh-copy-id agi@<host>).  Any X2 Ultra: the files, the firmware
#              version and the serial number of the robot they came from are noted in SOURCE.txt.
#   --archive  use a saved snapshot instead of ssh (a .tgz of the robot's share/aimdk_msgs/{msg,srv});
#
# Result: ros_ws/src/aimdk_msgs/{msg,srv,package.xml,CMakeLists.txt,SOURCE.txt}
set -eo pipefail
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$_HERE/.." && pwd)"
ROBOT="${X2_ROBOT_HOST:-10.0.1.41}"
USER_="${X2_ROBOT_USER:-agi}"
ARCHIVE=""
REMOTE_DIR="/agibot/software/common/share/aimdk_msgs"
while [ $# -gt 0 ]; do
  case "$1" in
    --robot) ROBOT="$2"; shift 2 ;;
    --user) USER_="$2"; shift 2 ;;
    --archive) ARCHIVE="$2"; shift 2 ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done

DST="$REPO/ros_ws/src/aimdk_msgs"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

if [ -n "$ARCHIVE" ]; then
  [ -f "$ARCHIVE" ] || { echo "archive not found: $ARCHIVE" >&2; exit 1; }
  echo "[fetch_robot_msgs] unpacking $ARCHIVE"
  tar xzf "$ARCHIVE" -C "$TMP"
  SOURCE="archive $(basename "$ARCHIVE")"
else
  # same host-key alias as the recorder (x2_teleop/recorder.py): one known_hosts entry "x2_soc1" for the cable and
  # the Wi-Fi address.  A robot with a different host key → "REMOTE HOST IDENTIFICATION HAS CHANGED":  ssh-keygen -R x2_soc1
  SSH=(ssh -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new -o HostKeyAlias=x2_soc1 "$USER_@$ROBOT")
  echo "[fetch_robot_msgs] ssh $USER_@$ROBOT:$REMOTE_DIR  (key authentication; ssh-copy-id $USER_@$ROBOT if this fails)"
  "${SSH[@]}" "cd $REMOTE_DIR && tar czf - msg srv" | tar xzf - -C "$TMP"
  # which robot the files came from (all files under /agibot/data/info are one-line facts of that unit)
  INFO="$("${SSH[@]}" 'printf "firmware %s, sn %s, interface %s" "$(cat /agibot/data/info/firmware_version 2>/dev/null)" \
      "$(cat /agibot/data/info/sn 2>/dev/null)" "$(grep -o "v[0-9][0-9.]*" /agibot/software/common/version.json 2>/dev/null | head -n1)"' \
      2>/dev/null | tr -d '\r' | head -c 200)"
  SOURCE="robot $USER_@$ROBOT ($(date +%Y-%m-%d)${INFO:+; $INFO})"
fi

[ -d "$TMP/msg" ] && [ -d "$TMP/srv" ] || { echo "msg/ and srv/ not found in the fetched tree" >&2; exit 1; }
rm -rf "$DST"
mkdir -p "$DST/msg" "$DST/srv"
# the robot ships every interface as .idl but only some as .msg/.srv → build from the .idl set (complete)
cp "$TMP"/msg/*.idl "$DST/msg/"
cp "$TMP"/srv/*.idl "$DST/srv/"
cp "$REPO/ros_ws/aimdk_msgs_pkg/package.xml.in" "$DST/package.xml"
cp "$REPO/ros_ws/aimdk_msgs_pkg/CMakeLists.txt.in" "$DST/CMakeLists.txt"
N_MSG=$(ls "$DST/msg" | wc -l); N_SRV=$(ls "$DST/srv" | wc -l)
printf 'source: %s\nmsg (idl): %s\nsrv (idl): %s\n' "$SOURCE" "$N_MSG" "$N_SRV" > "$DST/SOURCE.txt"
echo "[fetch_robot_msgs] $N_MSG msg + $N_SRV srv → $DST  ($SOURCE)"
for f in UpperBodyCommandArray.idl McCommonState.idl HandStateArray.idl AlertCodeArray.idl McActionCommand.idl; do
  [ -f "$DST/msg/$f" ] || echo "[fetch_robot_msgs] WARNING: $f missing — is this an X2 Ultra with the upper-body SDK?" >&2
done
for f in SetMcAction.idl GetHandType.idl SetMcInputSource.idl GetCurrentInputSource.idl; do
  [ -f "$DST/srv/$f" ] || echo "[fetch_robot_msgs] WARNING: $f missing" >&2
done
