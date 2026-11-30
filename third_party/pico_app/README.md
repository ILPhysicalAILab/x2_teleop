# PICO headset app (XRoboToolkit client)

`com.xrobotoolkit.client/` holds the XRoboToolkit headset app exactly as installed on one of our PICO 4 Ultra
headsets (`VERSION.txt`: version, date, headset it was copied from).  `scripts/pico_app.sh pull` refreshes it from a
headset, `scripts/pico_app.sh install` puts it on another headset over adb.

Upstream: https://github.com/XR-Robotics/XRoboToolkit-Unity-Client (MIT, Copyright (c) 2025 XR Robotics).  The build
embeds the PICO Unity Integration SDK, which is governed by PICO's own license — fine for our internal use; check that
license before publishing this repository.
