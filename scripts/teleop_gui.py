#!/usr/bin/env python3
"""Operator GUI (PyQt5) for the X2 Ultra PICO teleop.

  scripts/gui.sh                      # sources the ROS environment and starts this
  python3 scripts/teleop_gui.py       # same, with ROS already sourced (scripts/env_robot.sh)

Targets: Robot wired (10.0.1.41) · Robot Wi-Fi (editable robot address; the laptop routes the robot's wired subnet through it,
"Add route") · Simulator (domain 42).  Everything the GUI changes lives in ~/.config/x2_teleop (settings, the generated node
config, the Fast DDS profile); the repository config and the robot are never modified.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-monitor", action="store_true", help="do not start the ROS monitor (layout checks without ROS)")
    ap.add_argument("--screenshot", default=None, help="render the window to this PNG and exit (QT_QPA_PLATFORM=offscreen)")
    args = ap.parse_args()

    import os

    from x2_teleop.gui.settings import gui_environment, load_settings, write_user_config
    os.environ.update(gui_environment())      # Fast DDS profile: read once per process, so before the first rclpy context

    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import QApplication
    from x2_teleop.gui.main_window import MainWindow
    from x2_teleop.gui.theme import STYLESHEET

    app = QApplication(sys.argv)
    app.setStyleSheet(STYLESHEET)
    app.setFont(QFont("Noto Sans CJK KR", 10))
    settings = load_settings()
    write_user_config(settings)
    win = MainWindow(settings, start_monitor=not args.no_monitor and not args.screenshot)
    win.show()
    if args.screenshot:
        app.processEvents()
        win.grab().save(args.screenshot)
        return 0
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
