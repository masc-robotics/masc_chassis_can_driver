CHANGELOG
=========

All notable changes to this repository are documented in this file.

1.0.0 (2026-05-21)
------------------

Initial release.

Main features:

* ``masc_chassis_can_sdk`` pure C++ CAN V10 SDK with SocketCAN transport,
  typed frame packing/parsing, runtime cache, callbacks, health snapshots, and
  CAN frame diagnostics.
* ``masc_chassis_msgs`` ROS1/ROS2 interfaces for chassis status, communication
  status, BMS status, drive motor feedback, servo motor feedback, RC feedback,
  CAN frame statistics, and one-shot control services.
* ``masc_chassis_ros_driver`` ROS1/ROS2 driver with ``cmd_vel`` control,
  odometry, optional TF publishing, and chassis/BMS/motor/servo/IMU/RC feedback
  topics.
* One-shot services for motion mode switching, tow mode, fault clearing, and
  servo auto-calibration.
* Automatic standstill park-mode request with configurable auto-lock and
  auto-unlock behavior.
* CAN setup and usage documentation for SocketCAN, SLCAN, gs_usb, and
  systemd-networkd deployment.
