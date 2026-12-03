/**********************************************************************************************************************
Copyright (c) 2025 Seyond
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For Seyond LiDAR SDK Library
(2-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**********************************************************************************************************************/

#pragma once

#include <string>
#include <sstream>
#include <seyond/log/log.hpp>
#include <seyond/common/version.hpp>

namespace seyond {

enum SourceType {
  UNKNOWN_SOURCE = 0,
  ONLINE = 1,
  ONLINE_NO_HTTP,
  PCAP_FILE,
  PCAP_ONLINE,
  RAW_FILE
};

inline bool isOnlineSource(SourceType source_type) {
  return source_type == ONLINE || source_type == PCAP_ONLINE || source_type == ONLINE_NO_HTTP;
}

inline bool isLidarOnlineSource(SourceType source_type) {
  return source_type == ONLINE || source_type == PCAP_ONLINE;
}

inline std::string getDriverVersion() {
  std::stringstream ss;
  ss << SEYOND_SDK_VERSION_MAJOR << "." << SEYOND_SDK_VERSION_MINOR << "." << SEYOND_SDK_VERSION_PATCH;
  return ss.str();
}

inline std::string sourceTypeToStr(SourceType source_type) {
  switch (source_type) {
    case ONLINE:
      return "ONLINE";
    case ONLINE_NO_HTTP:
      return "ONLINE_NO_HTTP";
    case PCAP_FILE:
      return "PCAP_FILE";
    case PCAP_ONLINE:
      return "PCAP_ONLINE";
    case RAW_FILE:
      return "RAW_FILE";
    default:
      return "UNKNOWN_SOURCE";
  }
}

enum LidarType {
  UNKNOWN_LIDAR = 0,
  FALCON_K,
  ROBIN_W_GENERIC,
  ROBIN_W_1_4,
  ROBIN_E_LITE,
  ROBIN_E2X,
  ROBIN_E2,
  HUMMINGBIRD_D1
};

enum InnoLidarType {
  INNO_LIDAR_TYPE_FALCON = 0,  // FalconK1
  INNO_LIDAR_TYPE_ROBINW = 1,
  INNO_LIDAR_TYPE_ROBINE = 2,
  INNO_LIDAR_TYPE_FALCONII_DOT_1 = 3,  // Falcon2.1
  INNO_LIDAR_TYPE_FALCONK2 = 3,        // FalconK2
  INNO_LIDAR_TYPE_FALCONIII = 4,
  INNO_LIDAR_TYPE_ROBINELITE = 5,
  INNO_LIDAR_TYPE_ROBINE2X = 6,
  INNO_LIDAR_TYPE_HB = 7,
  INNO_LIDAR_TYPE_ROBINE2 = 8,
  INNO_LIDAR_TYPE_ROBINE2XPRO = 9,
  INNO_LIDAR_TYPE_MERLIN = 10,
  INNO_LIDAR_TYPE_ROBINW_V1_4 = 11,  // ROBINW 1.4
  INNO_LIDAR_TYPE_ROBINE2PRO = 12
};

enum InnoReflectanceMode {
  INNO_REFLECTANCE_MODE_NONE = 0,
  INNO_REFLECTANCE_MODE_INTENSITY = 1,
  INNO_REFLECTANCE_MODE_REFLECTIVITY = 2,
  INNO_REFLECTANCE_MODE_MAX = 3,
};

enum InnoMultipleReturnMode {
  INNO_MULTIPLE_RETURN_MODE_NONE = 0,
  INNO_MULTIPLE_RETURN_MODE_SINGLE = 1,
  INNO_MULTIPLE_RETURN_MODE_2_STRONGEST = 2,
  // one strongest return and one furthest return
  INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST = 3,
  INNO_MULTIPLE_RETURN_MODE_MAX
};

enum InnoItemType {
  INNO_ITEM_TYPE_NONE = 0,
  // Falcon SPHERE POINTCLOUD, InnoBlock
  INNO_ITEM_TYPE_SPHERE_POINTCLOUD = 1,
  INNO_ITEM_TYPE_MESSAGE = 2,
  INNO_ITEM_TYPE_MESSAGE_LOG = 3,
  // Falcon SPHERE POINTCLOUD, InnoXyzPoint
  INNO_ITEM_TYPE_XYZ_POINTCLOUD = 4,

  // ROBIN_E SPHERE POINTCLOUD, InnoEnBlock
  INNO_ROBINE_ITEM_TYPE_SPHERE_POINTCLOUD = 5,
  // ROBIN_E SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_ROBINE_ITEM_TYPE_XYZ_POINTCLOUD = 6,

  // ROBIN_W SPHERE POINTCLOUD, InnoEnBlock
  INNO_ROBINW_ITEM_TYPE_SPHERE_POINTCLOUD = 7,
  // ROBIN_W SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_ROBINW_ITEM_TYPE_XYZ_POINTCLOUD = 8,

  // Falcon2.1 SPHERE POINTCLOUD, InnoEnBlock
  INNO_FALCONII_DOT_1_ITEM_TYPE_SPHERE_POINTCLOUD = 9,
  // Falcon2.1 XYZ POINTCLOUD, InnoEnXyzPoint
  INNO_FALCONII_DOT_1_ITEM_TYPE_XYZ_POINTCLOUD = 10,

  // FalconIII
  INNO_FALCONIII_ITEM_TYPE_SPHERE_POINTCLOUD = 11,
  INNO_FALCONIII_ITEM_TYPE_XYZ_POINTCLOUD = 12,

  // ROBINW COMPACT POINTCLOUD, InnoCoPoint
  INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD = 13,

  // ROBIN_E lite SPHERE POINTCLOUD
  INNO_ROBINELITE_ITEM_TYPE_SPHERE_POINTCLOUD = 14,
  // ROBIN_E lite SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_ROBINELITE_ITEM_TYPE_XYZ_POINTCLOUD = 15,
  // ROBINELITE COMPACT POINTCLOUD, InnoCoPoint
  INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD = 16,

  // ROBIN_E2X SPHERE POINTCLOUD
  INNO_ROBINE2X_ITEM_TYPE_SPHERE_POINTCLOUD = 17,
  // ROBIN_E2X SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_ROBINE2X_ITEM_TYPE_XYZ_POINTCLOUD = 18,
  // ROBINE2X COMPACT POINTCLOUD, InnoCoPoint
  INNO_ROBINE2X_ITEM_TYPE_COMPACT_POINTCLOUD = 19,

  // HUMMINGBIRD SPHERE POINTCLOUD
  INNO_HB_ITEM_TYPE_SPHERE_POINTCLOUD = 20,
  // HUMMINGBIRD SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_HB_ITEM_TYPE_XYZ_POINTCLOUD = 21,
  // HUMMINGBIRD COMPACT POINTCLOUD, InnoCoPoint
  INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD = 22,

  // ROBIN_E2 SPHERE POINTCLOUD
  INNO_ROBINE2_ITEM_TYPE_SPHERE_POINTCLOUD = 23,
  // ROBIN_E2 SPHERE POINTCLOUD, InnoEnXyzPoint
  INNO_ROBINE2_ITEM_TYPE_XYZ_POINTCLOUD = 24,
  // ROBINE2 COMPACT POINTCLOUD, InnoCoPoint
  INNO_ROBINE2_ITEM_TYPE_COMPACT_POINTCLOUD = 25,

  INNO_ROBINW_V1_4_ITEM_TYPE_COMPACT_POINTCLOUD = 26,

  // ROBINW AngleHV TABLE
  INNO_ROBINW_ITEM_TYPE_ANGLEHV_TABLE = 100,
  // ROBINELITE AngleHV TABLE
  INNO_ROBINE_LITE_TYPE_ANGLEHV_TABLE = 101,
  // RingId Table
  INNO_FALCON_RING_ID_TABLE = 102,
  // HUMMINGBIRD AngleHV TABLE
  INNO_HB_ITEM_TYPE_ANGLEHV_TABLE = 103,
  // ROBIN_E2X AngleHV TABLE
  INNO_ROBINE2X_TYPE_ANGLEHV_TABLE = 104,
  // ROBINE2 AngleHV TABLE
  INNO_ROBINE2_TYPE_ANGLEHV_TABLE = 105,
  // ROBINW V1.4 AngleHV TABLE
  INNO_ROBINW_V1_4_ITEM_TYPE_ANGLEHV_TABLE = 106,
  INNO_ITEM_TYPE_MAX = 107,
};

// Remote Lidar Message Level
enum InnoMessageLevel {
  INNO_MESSAGE_LEVEL_FATAL = 0,
  INNO_MESSAGE_LEVEL_CRITICAL = 1,
  INNO_MESSAGE_LEVEL_ERROR = 2,
  INNO_MESSAGE_LEVEL_TEMP = 3,
  INNO_MESSAGE_LEVEL_WARNING = 4,
  INNO_MESSAGE_LEVEL_DEBUG = 5,
  INNO_MESSAGE_LEVEL_INFO = 6,
  INNO_MESSAGE_LEVEL_TRACE = 7,
  INNO_MESSAGE_LEVEL_DETAIL = 8,
  INNO_MESSAGE_LEVEL_MAX = 9,
};

enum InnoMessageCode {
  INNO_MESSAGE_CODE_NONE = 0,
  INNO_MESSAGE_CODE_LIB_VERSION_MISMATCH,    // not used now
  INNO_MESSAGE_CODE_READ_TIMEOUT,
  INNO_MESSAGE_CODE_CANNOT_READ,             // not used now
  INNO_MESSAGE_CODE_BAD_CONFIG_YAML,
  INNO_MESSAGE_CODE_OVERHEAT_PROTECTION,
  INNO_MESSAGE_CODE_TO_NON_WORKING_MODE,
  INNO_MESSAGE_CODE_READ_FILE_END,           // not used now
  INNO_MESSAGE_CODE_RAW_RECORDING_FINISHED,  // not used now
  INNO_MESSAGE_CODE_NEW_START,
  INNO_MESSAGE_CODE_ROI_CHANGED,
  INNO_MESSAGE_CODE_GALVO_MIRROR_CHECK_RESULT = 10001,
  INNO_MESSAGE_CODE_MAX_DISTANCE_CHECK_RESULT = 10002,
};

inline bool isTableItem(uint32_t item_type) {
  return item_type == INNO_ROBINW_ITEM_TYPE_ANGLEHV_TABLE ||
         item_type == INNO_ROBINE_LITE_TYPE_ANGLEHV_TABLE ||
         item_type == INNO_FALCON_RING_ID_TABLE ||
         item_type == INNO_ROBINE2X_TYPE_ANGLEHV_TABLE ||
         item_type == INNO_ROBINE2_TYPE_ANGLEHV_TABLE ||
         item_type == INNO_HB_ITEM_TYPE_ANGLEHV_TABLE ||
         item_type == INNO_ROBINW_V1_4_ITEM_TYPE_ANGLEHV_TABLE;
}

inline bool isMessageItem(uint32_t item_type) {
  return item_type == INNO_ITEM_TYPE_MESSAGE ||
         item_type == INNO_ITEM_TYPE_MESSAGE_LOG;
}

inline bool isCompactLidar(LidarType lidar_type) {
  return lidar_type == ROBIN_W_GENERIC ||
         lidar_type == ROBIN_W_1_4 ||
         lidar_type == ROBIN_E_LITE ||
         lidar_type == ROBIN_E2X ||
         lidar_type == ROBIN_E2 ||
         lidar_type == HUMMINGBIRD_D1;
}

inline LidarType itemToLidarType(uint32_t item_type) {
  if (item_type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD) {
    return FALCON_K;
  } else if (item_type == INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return ROBIN_W_GENERIC;
  } else if (item_type == INNO_ROBINW_V1_4_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return ROBIN_W_1_4;
  } else if (item_type == INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return ROBIN_E_LITE;
  } else if (item_type == INNO_ROBINE2X_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return ROBIN_E2X;
  } else if (item_type == INNO_ROBINE2_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return ROBIN_E2;
  } else if (item_type == INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD) {
    return HUMMINGBIRD_D1;
  }

  return UNKNOWN_LIDAR;
}

inline std::string lidarTypeToStr(LidarType lidar_type) {
  switch (lidar_type) {
    case FALCON_K:
      return "Falcon_K";
    case ROBIN_W_GENERIC:
      return "Robin_W";
    case ROBIN_W_1_4:
      return "Robin_W1.4";
    case ROBIN_E_LITE:
      return "Robin_E1X";
    case ROBIN_E2X:
      return "Robin_E2X";
    case ROBIN_E2:
      return "Robin_E2";
    case HUMMINGBIRD_D1:
      return "Hummingbird_D1";
    default:
      return "UNKNOWN_LIDAR";
  }
}

struct TransformParam {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;

  void print() const {
    SY_LOG_INFO("x: %f", x);
    SY_LOG_INFO("y: %f", y);
    SY_LOG_INFO("z: %f", z);
    SY_LOG_INFO("roll: %f", roll);
    SY_LOG_INFO("pitch: %f", pitch);
    SY_LOG_INFO("yaw: %f", yaw);
  }
};

struct SourceParam {
  std::string source_ip = "";
  uint16_t source_port = 8010;
  uint16_t udp_port = 0;
  uint16_t status_port = 0;
  uint16_t message_port = 0;
  std::string multicast_ip = "";
  std::string host_ip = "";
  std::string pcap_file = "";
  std::string raw_file = "";
  bool file_loop = true;
  bool speed_control = true;
  bool use_vlan = false;
  bool enable_progress_drag = false;

  void print() const {
    SY_LOG_INFO("source_ip: %s", source_ip.c_str());
    SY_LOG_INFO("source_port: %u", source_port);
    SY_LOG_INFO("udp_port: %u", udp_port);
    SY_LOG_INFO("status_port: %u", status_port);
    SY_LOG_INFO("message_port: %u", message_port);
    if (multicast_ip.empty()) {
      SY_LOG_INFO("dest_ip: %s", host_ip.c_str());
    } else {
      SY_LOG_INFO("multicast_ip: %s", multicast_ip.c_str());
      SY_LOG_INFO("host_ip: %s", host_ip.c_str());
    }
    SY_LOG_INFO("pcap_file: %s", pcap_file.c_str());
    SY_LOG_INFO("raw_file: %s", raw_file.c_str());
    SY_LOG_INFO("file_loop: %s", file_loop ? "true" : "false");
    SY_LOG_INFO("speed_control: %s", speed_control ? "true" : "false");
  }
};

struct ParserParam {
  std::string hv_table_file = "";
  int32_t coordinate_system = 1;
  TransformParam transform_param;

  void print() const {
    SY_LOG_INFO("hv_table_file: %s", hv_table_file.c_str());
    SY_LOG_INFO("coordinate_system: %d", coordinate_system);
    transform_param.print();
  }
};

struct DriverConfig {
  uint32_t packet_pool_max = 1000;
  uint32_t point_cloud_pool_max = 100;
  uint32_t point_cloud_reserve_size = 200000;
  uint32_t http_request_retry_times = 1;
  bool enable_message_callback = false;

  void print() const {
    SY_LOG_INFO("packet_pool_max: %u", packet_pool_max);
    SY_LOG_INFO("point_cloud_pool_max: %u", point_cloud_pool_max);
    SY_LOG_INFO("point_cloud_reserve_size: %u", point_cloud_reserve_size);
    SY_LOG_INFO("http_request_retry_times: %u", http_request_retry_times);
    SY_LOG_INFO("enable_message_callback: %s", enable_message_callback ? "true" : "false");
  }
};

struct DriverParam {
  SourceType source_type = UNKNOWN_SOURCE;
  LidarType lidar_type = UNKNOWN_LIDAR;
  SourceParam source_param;
  ParserParam parser_param;
  DriverConfig config;

  void print() const {
    SY_LOG_INFO("------------------------------------------------------");
    SY_LOG_INFO("           Lidar Driver Version: v%s", getDriverVersion().c_str());
    SY_LOG_INFO("------------------------------------------------------");
    SY_LOG_INFO("             Seyond Driver Parameters ");
    SY_LOG_INFO("source_type: %s", sourceTypeToStr(source_type).c_str());
    SY_LOG_INFO("lidar_type: %s", lidarTypeToStr(lidar_type).c_str());
    source_param.print();
    parser_param.print();
    config.print();
    SY_LOG_INFO("------------------------------------------------------");
  }
};

struct LidarVersion {
  int32_t firmware_sequence;
  std::string software_version;  // pcs build tag
  std::string firmware_version;  // firmware build tag

  void print() const {
    SY_LOG_INFO("firmware_sequence: %d", firmware_sequence);
    SY_LOG_INFO("software_version: %s", software_version.c_str());
    SY_LOG_INFO("firmware_version: %s", firmware_version.c_str());
  }
};

}  // namespace seyond
