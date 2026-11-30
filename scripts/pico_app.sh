#!/usr/bin/env bash
# XRoboToolkit headset app (PICO 4 Ultra): copy it off a headset that has it, install it on another one.
#
#   scripts/pico_app.sh pull      # headset → third_party/pico_app/<package>/  (base.apk + split apks, VERSION.txt)
#   scripts/pico_app.sh install   # third_party/pico_app/<package>/ → headset
#   scripts/pico_app.sh info      # what the connected headset has installed
#
# The headset needs developer mode + USB debugging (PICO: Settings → Developer; accept the "Allow USB debugging"
# prompt inside the headset the first time).  Several headsets connected: export ANDROID_SERIAL=<serial> (adb devices).
# The package name defaults to the upstream client (XR-Robotics/XRoboToolkit-Unity-Client); override with XRT_PACKAGE.
set -eo pipefail
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$_HERE/.." && pwd)"
PKG="${XRT_PACKAGE:-com.xrobotoolkit.client}"
DIR="$REPO/third_party/pico_app/$PKG"
CMD="${1:-}"

need_device() {
  command -v adb >/dev/null || { echo "adb not found: sudo apt install adb" >&2; exit 1; }
  local n
  n=$(adb devices | awk 'NR>1 && $2=="device"' | wc -l)
  if [ "$n" = 0 ]; then
    adb devices | awk 'NR>1 && $2=="unauthorized"{u=1} END{if(u) print "headset found but not authorised: put the headset on and accept the USB debugging prompt" > "/dev/stderr"}'
    echo "no headset in 'adb devices' (USB cable, developer mode, USB debugging)" >&2; exit 1
  fi
  if [ "$n" -gt 1 ] && [ -z "$ANDROID_SERIAL" ]; then
    echo "several devices connected: export ANDROID_SERIAL=<serial> (adb devices)" >&2; exit 1
  fi
}

prop() { adb shell getprop "$1" 2>/dev/null | tr -d '\r'; }
pkg_field() { adb shell dumpsys package "$PKG" 2>/dev/null | tr -d '\r' | grep -m1 -oE "$1=[^ ]+" | cut -d= -f2; }

case "$CMD" in
  info)
    need_device
    echo "headset: $(prop ro.product.model) ($(prop ro.product.brand)), serial $(adb get-serialno), OS $(prop ro.build.version.release) / $(prop ro.build.display.id)"
    if adb shell pm path "$PKG" >/dev/null 2>&1; then
      echo "$PKG: versionName $(pkg_field versionName), versionCode $(pkg_field versionCode)"
      adb shell pm path "$PKG" | tr -d '\r' | sed 's/^package:/  /'
    else
      echo "$PKG: not installed"
    fi
    ;;
  pull)
    need_device
    mapfile -t PATHS < <(adb shell pm path "$PKG" | tr -d '\r' | sed -n 's/^package://p')
    [ "${#PATHS[@]}" -gt 0 ] || { echo "$PKG is not installed on this headset (XRT_PACKAGE=<name> for another package)" >&2; exit 1; }
    rm -rf "$DIR" && mkdir -p "$DIR"
    for p in "${PATHS[@]}"; do adb pull "$p" "$DIR/" >/dev/null && echo "  $(basename "$p")  $(du -h "$DIR/$(basename "$p")" | cut -f1)"; done
    {
      echo "package: $PKG"
      echo "versionName: $(pkg_field versionName)"
      echo "versionCode: $(pkg_field versionCode)"
      echo "pulled: $(date +%Y-%m-%d) from $(prop ro.product.model) ($(prop ro.build.display.id))"
      echo "files: $(ls "$DIR" | grep '\.apk$' | tr '\n' ' ')"
    } > "$DIR/VERSION.txt"
    cat "$DIR/VERSION.txt"
    ;;
  install)
    need_device
    [ -d "$DIR" ] && ls "$DIR"/*.apk >/dev/null 2>&1 || { echo "no apk under $DIR — run 'pull' on a headset that has the app" >&2; exit 1; }
    mapfile -t APKS < <(ls "$DIR"/*.apk)
    echo "installing $PKG ($(grep -m1 versionName "$DIR/VERSION.txt" 2>/dev/null)) on $(prop ro.product.model) $(adb get-serialno)"
    if [ "${#APKS[@]}" = 1 ]; then adb install -r -g "${APKS[0]}"; else adb install-multiple -r -g "${APKS[@]}"; fi
    "$0" info
    ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac
