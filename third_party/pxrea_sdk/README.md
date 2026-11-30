# PXREARobotSDK (prebuilt, x86_64)

`linux_x86_64/libPXREARobotSDK.so` is the prebuilt client library of the XRoboToolkit PC Service
(XR-Robotics/XRoboToolkit-PC-Service, `RoboticsService/SDK/linux/64`, Apache License 2.0 — see LICENSE).
The PICO Python binding (`third_party/XRoboToolkit-PC-Service-Pybind`) links against it.

`scripts/setup_env.sh` prefers the copy installed with the PC Service (`/opt/apps/roboticsservice/SDK/x64/`)
so the binding always matches the running service, and falls back to this file.
