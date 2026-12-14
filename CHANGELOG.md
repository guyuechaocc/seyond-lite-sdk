# CHANGELOG
## [v1.0.19] (2026-12-14)
### Changed
- Support Fake lidar.

## [v1.0.18] (2026-12-03)
### Changed
- Support new RW1.4 lidar firmware with new packet format.

## [v1.0.17] (2026-11-17)
### Changed
- Improve point cloud decode performance by caching `MathTables` and block header fields outside the point loop, and filling points in place via `emplace_back()`/`back()`.
- Rename the inner `h_angle` variable to `h_angle_inno` in the nps interpolation code of Robin parsers to avoid shadowing.

## [v1.0.16] (2026-11-13)
### Fixed
- Fix point cloud publishing issue in `LidarDriver::publishFrame()`: frames without points are no longer dropped.

## [v1.0.15] (2026-10-30)
### Added
- Add Json parsing support for lidar http response.


## [v1.0.14] (2026-10-21)
### Added
- Add RW1.4 lidar support.
- Add json.hpp for json parsing.
- Align the LidarFault enum definition with the internal SDK.
- Add Falcon-K IMU correction support.


## [v1.0.13] (2026-9-21)
### Fixed
- Fix socket source get item type timeout issue when the first packet is not a data packet.

## [v1.0.12] (2026-9-15)
### Fixed
- Fix the speed control issue in File Source when the first packet is not a data packet.

## [v1.0.11] (2026-9-11)
### Added
- Add Logger::setLogFile() to support logging to a file.
- Add Logger::getLogLevel() to retrieve the current log level.
- Add progress drag interface in file source.

### Fixed
- Fix file source stop()/start() is_first_pkt_ reset issue.


## [v1.0.10] (2026-07-31)
### Added
- Support Robin-E2 lidar.

### Fixed
- Fix Falcon-K cuda parser return_number error.


## [v1.0.9] (2026-07-09)

### Changed
- Remove HB Lidar Fov filtering.

### Fixed
- Added isLidarOnlineSource preserving orignal semantics; isOnlineSource now includes ONLINE_NO_HTTP source types.
- Changed source_exit_status_ and is_waiting_for_packet_ to atomic variables to fix potential thread safety issues in lidar driver.
- Added null check in resetPointCLoud() to avoid potential null pointer dereference in parser.
- Removed inet_ntoa() call in PcapSource and replaced with direct uint32_t comparison for source IP filtering to fix potential thread safety issues and improve performance.
- Fixed http_request_retry_times semantic error.


## [v1.0.8] (2026-05-27)

### Added
- Add upgradeFirmware api in HttpClient for firmware upgrade.

### Changed
- Update HttpClient function name style to camelCase.
- Change LidarType UNKNOWN to UNKNOWN_LIDAR to avoid conflict with other UNKNOWN enum values.
- Delete LidarPointCloud::points_num member, as it can be obtained from points.size() or pointsNum() function.
- Convert MathTables to singleton pattern to share sin/cos lookup tables across all Parser instances.

### Fixed
- Fix thread safety issues in the log module.
- Fix Mingw64 log timestamp formatting issue.
- Ensure udp port is not 0 before creating socket in SocketSource.
- Fix default log callback level issue.
- Fix socket source ip string check issue.
- Add include guard in version.hpp
- Add safe stoi for http response parsing.
- Ensure close pcap handle when finding interface in PcapOnlineSource.
- Change the keyword of log helper functions from static to inline.
- Fix misorder static variable issue in lidar driver, add misorder count and reset mechanism.
- Add static_assert size checks for all packed protocol structs in Parsers.
- Fix MinGW64 compilation issues related to struct packing and static_asserts in parser_FK.hpp.
- Fix MSVC compilation issues related to struct packing and static_asserts in parser_FK.hpp.



## [v1.0.7] (2026-04-27)

### Added
- Add Cuda support.
- Add CMake toolchain file for Mingw64.
- Add ONLINE_NO_HTTP source type for simulation mode without HTTP interaction.

### Fixed
- Fix PcapOnlineSource Segmentation Fault issue when initialization fails.

### Changed
- Adapt packet size validation to support UDP packets with padding for consistent packet sizes.
- Update FK parser, delete decodeInnoDataPacketV2 function.
- Update RE2X HVtable name.
- Update README files.

## [v1.0.6] (2026-01-09)

### Removed
- Remove directPushPacket and getStatusInfo api.

### Changed
- Update access specifiers of some members in LidarDriver to protected.
- Update InnoStatusPacket info.

### Added
- Add status packet callback api in LidarDriver.
- Add LidarFault enum definition.
- Add doc files.
- Add getAttribute and setAttribute api in HttpClient.
- Add is_complete, lossed_packets and expected_packets members in PointCloud structure.

### Fixed
- Fix the state update in stop() api.
- Clear socket kernel buffer when starting receiving packets.
- Update host_ip info printing in DriverParam.


## [v1.0.5] (2025-12-19)

### Changed
- Update Copyright info in code files.
- Update log macro definition.

### Fixed
- Fix HV table size check issue.
- Support lidar simulator HV table api.


## [v1.0.4] (2025-11-11)

### Added
- Support QNX compilation.
- Add pcl_pcd_saver tool to save point cloud to PCD files.

### Changed
- Update RobinE2 lidar nps correction.
- Change ROBIN_E2 to ROBIN_E2X.

### Fixed
- Add inline keyword to fix multiple definition error.

## [v1.0.3] (2025-10-22)

### Added
- Support RobinE2 lidar nps correction.

### Fixed
- Fix Vlan tag parsing issue.
- Fix getStatusInfo access issue.

## [v1.0.2] (2025-09-24)

### Added
- Support pybind11 module for seyond-lite-sdk.
- Support Falcon ring_id parsing.

### Fixed
- Fix http api url for new http server.
- Fix Socket source stop exception.

## [v1.0.1] (2025-09-12)

### Added
- Support latency calculation for pcap files.
- Support message packet parsing.
- Support commonly used http commands.
- Add a timeout mechanism for getting lidar item type.

### Changed
- Remove RWG nps pin correction.

## [v1.0.0] (2025-08-28)

### Added
- Initial release.
