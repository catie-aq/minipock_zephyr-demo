# Changelog

## [Unreleased]

### Changed

- [Base Application](app/base_application): Publish `odom_raw` as `nav_msgs/Odometry` (pose, robot-frame velocity computed on the board, fixed diagonal covariances) instead of `PoseStamped`.

### Fixed

- [Base Application](app/base_application): Fix LaserScan and PoseStamped message buffers (`frame_id` size/capacity, `ranges`/`intensities` capacity).
- [Base Application](app/base_application): Fix LiDAR angle truncation caused by integer division.
- [Base Application](app/base_application): Fix LaserScan `angle_increment`, `angle_max` and wrap-around computation.

## [v2.2.0]

### Added

- [Base Application](app/base_application): Add firmware update.
- [Base Application](app/base_application): Add micro-ROS agent reconnection.
- [Base Application](app/base_application): Add shell commands for updating and setting parameters.

### Changed

- [Base Application](app/base_application): Store settings in the flash memory (SSID, password, IP address, namespace).

## [v2.1.0]

### Added

- [Base Application](app/base_application): Add namespace support.
- [Base Application](app/base_application): Add Wi-Fi support.

### Changed

- Update to Zephyr [69ad8937b16](https://github.com/zephyrproject-rtos/zephyr/tree/69ad8937b1696a42191f9b5d803bdfa8827192cd) (3.7.0+).
- Update to micro-ROS jazzy.
- Change board to Zest_Core_STM32H753ZI.

## [v2.0.0]

### Added

- Add devcontainer configuration.
- Add LiDAR LD19 module.
- Add LiDAR example.
- Send LiDAR message in the base application.

### Changed

- Update to Zephyr 3.5.0.
- Update odometry message from Odometry to PoseStamped.
- Update micro-ROS communication from serial to UDP.

## [v1.0.0]

_Initial release._

[v1.0.0]: https://github.com/catie-aq/minipock_zephyr-demo/releases/tag/v1.0.0
[v2.0.0]: https://github.com/catie-aq/minipock_zephyr-demo/releases/tag/v2.0.0
[v2.1.0]: https://github.com/catie-aq/minipock_zephyr-demo/releases/tag/v2.1.0
[v2.2.0]: https://github.com/catie-aq/minipock_zephyr-demo/releases/tag/v2.2.0
