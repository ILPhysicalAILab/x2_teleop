#!/usr/bin/env python3
"""Fast DDS discovery profile for the robot + Wi-Fi route check (laptop side; see x2_teleop/netcfg.py).

  scripts/fastdds_profile.py --out PATH          write the profile (default: ~/.config/x2_teleop/fastdds_robot.xml), print its path
  scripts/fastdds_profile.py --check-route IP    exit 0 when the robot subnet is reachable via the robot's Wi-Fi address IP (or a
                                                 cable); else print the nmcli commands that add the persistent route and exit 1
  scripts/fastdds_profile.py --add-route IP      run those nmcli commands (NetworkManager may ask for authentication)
  scripts/fastdds_profile.py --default-wifi-ip   print network.default_wifi_ip from the config
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from x2_teleop.config import load_config, network_config  # noqa: E402
from x2_teleop.netcfg import (active_wifi_connection, add_wifi_route, nm_route_commands, nm_routes, route_status,  # noqa: E402
                              write_fastdds_profile)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default=None, help="profile path to write")
    ap.add_argument("--check-route", metavar="IP", default=None)
    ap.add_argument("--add-route", metavar="IP", default=None)
    ap.add_argument("--default-wifi-ip", action="store_true")
    a = ap.parse_args()
    net = network_config(load_config(a.config))
    if a.default_wifi_ip:
        print(net.default_wifi_ip)
        return 0
    if a.add_route:
        ok, log = add_wifi_route(net, a.add_route)
        print("\n".join(log))
        print("route added" if ok else "route NOT added")
        return 0 if ok else 1
    if a.check_route:
        st = route_status(net, a.check_route)
        print(f"route to {net.soc1_ip}: {st.detail}")
        if st.ok:
            return 0
        con = active_wifi_connection()
        if con is None:
            print("no active NetworkManager Wi-Fi connection", file=sys.stderr)
            return 1
        print("add it with (persistent, laptop only):")
        for cmd in nm_route_commands(con[0], con[1], net, a.check_route, nm_routes(con[0])):
            print("  " + " ".join(f'"{c}"' if " " in c else c for c in cmd))
        return 1
    from x2_teleop.gui.settings import FASTDDS_PROFILE_FILE
    print(write_fastdds_profile(net, Path(a.out) if a.out else FASTDDS_PROFILE_FILE))
    return 0


if __name__ == "__main__":
    sys.exit(main())
