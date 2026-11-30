#!/usr/bin/env bash
# Add an application-menu entry (user-local) that starts the operator GUI.  Usage: scripts/install_desktop_launcher.sh
_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$_HERE/.." && pwd)"
DEST="$HOME/.local/share/applications/x2-teleop.desktop"
mkdir -p "$(dirname "$DEST")"
cat > "$DEST" <<DESK
[Desktop Entry]
Type=Application
Name=X2 Teleop (IL ROBOTICS)
Comment=PICO → AgiBot X2 Ultra teleoperation GUI
Exec=bash -lc 'cd "$REPO" && scripts/gui.sh'
Terminal=false
Categories=Utility;
DESK
chmod +x "$DEST"
echo "installed $DEST"
