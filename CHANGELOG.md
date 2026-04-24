# CHANGELOG 

## [v1.0.7] (2026-04-24)

### Added
- Add Cuda support.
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
- Add get_attribute and set_attribute api in HttpClient.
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
