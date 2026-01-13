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

#include <seyond/thirdparty/httplib.h>

#include <string>
#include <vector>

#include <seyond/common/driver_param.hpp>
#include <seyond/log/log.hpp>

namespace seyond {
class HttpClient {
 public:
  explicit HttpClient(const SourceParam& param);

  ~HttpClient() = default;

  bool get_pcs_enabled(int32_t& pcs_enabled);
  bool get_hv_table(std::vector<uint8_t>& buffer);
  bool get_udp_ports_ip(uint16_t& data_port, uint16_t& status_port, uint16_t& message_port, std::string& multicast_ip,
                        std::string& host_ip);
  bool get_lidar_version(LidarVersion& lidar_version);
  bool get_reflectance_mode(InnoReflectanceMode& reflectance_mode);
  bool get_return_mode(InnoMultipleReturnMode& return_mode);
  bool get_attribute(const std::string& attribute_name, std::string& attribute_value);


  bool set_lidar_reboot();
  bool set_pcs_enabled(int32_t pcs_enabled);
  bool set_reflectance_mode(InnoReflectanceMode reflectance_mode);
  bool set_return_mode(InnoMultipleReturnMode return_mode);
  bool set_falcon_ring_id_table(int32_t falcon_ring_id_table);
  bool set_attribute(const std::string& attribute_name, const std::string& attribute_value);



 private:
  bool get_value_from_response(const std::string& response, const std::string start_key,
                               const std::string end_key, std::string& value);

  httplib::Client client_;
};

inline HttpClient::HttpClient(const SourceParam& param) :
  client_(param.source_ip, param.source_port) {
  client_.set_connection_timeout(5);
}

inline bool HttpClient::get_pcs_enabled(int32_t& pcs_enabled) {
  auto res = client_.Get("/command/?get_enabled");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    try {
      float tmp = std::stof(response);
      pcs_enabled = static_cast<int32_t>(tmp);
    } catch (const std::exception& e) {
      SY_LOG_ERROR("Failed to parse pcs enabled response: [%s]", response.c_str());
      return false;
    }
    return true;
  }
  return false;
}

inline bool HttpClient::get_hv_table(std::vector<uint8_t>& buffer) {
  auto res = client_.Get("/command/?get_anglehv_table");
  if (res && res->status == 200) {
    buffer.assign(res->body.begin(), res->body.end());
    return true;
  }
  return false;
}

inline bool HttpClient::get_udp_ports_ip(uint16_t& data_port, uint16_t& status_port, uint16_t& message_port,
                                  std::string& multicast_ip, std::string& host_ip) {
  auto res = client_.Get("/command/?get_udp_ports_ip");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    std::vector<std::string> result;
    std::istringstream iss(response);
    std::string item;
    while (std::getline(iss, item, ',')) {
      result.push_back(item);
    }

    if (result.size() == 5) {
      data_port = std::stoi(result[0]);
      status_port = std::stoi(result[1]);
      message_port = std::stoi(result[2]);
      multicast_ip = "";
      host_ip = result[4];   // is dest ip
      if (result[3] == "eth0") {
        // broadcast address
      } else {
        // unicast address
      }

    } else if (result.size() == 6) {
      data_port = std::stoi(result[0]);
      status_port = std::stoi(result[1]);
      message_port = std::stoi(result[2]);
      multicast_ip = result[3];
      host_ip = result[5];
    } else {
      return false;
    }

    return true;
  }
  return false;
}

inline bool HttpClient::get_lidar_version(LidarVersion& lidar_version) {
  std::string tmp_str;
  auto res = client_.Get("/command/?get_sw_version");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    if (get_value_from_response(response, "BUILD_TAG: ", "-arm", tmp_str)) {
      lidar_version.software_version = tmp_str;
    } else if (get_value_from_response(response, "BUILD_TAG: ", "\n", tmp_str)) {
      lidar_version.software_version = tmp_str;
    } else {
      return false;
    }
  } else {
    return false;
  }
  res = client_.Get("/command/?get_fw_version");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    if (get_value_from_response(response, "Firmware Version: ", "\n", tmp_str)) {
      lidar_version.firmware_version = tmp_str;
    } else {
      return false;
    }

    if (get_value_from_response(response, "build-seq: ", "\n", tmp_str)) {
      try {
        lidar_version.firmware_sequence = std::stoi(tmp_str);
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse firmware sequence response: [%s]", tmp_str.c_str());
        return false;
      }
    } else {
      return false;
    }

  } else {
    return false;
  }
  return true;
}

inline bool HttpClient::get_reflectance_mode(InnoReflectanceMode& reflectance_mode) {
  auto res = client_.Get("/command/?get_reflectance_mode");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    try {
      float tmp = std::stof(response);
      reflectance_mode = static_cast<InnoReflectanceMode>(static_cast<int32_t>(tmp));
    } catch (const std::exception& e) {
      SY_LOG_ERROR("Failed to parse reflectance mode response: [%s]", response.c_str());
      return false;
    }
    return true;
  }
  return false;
}

inline bool HttpClient::get_return_mode(InnoMultipleReturnMode& return_mode) {
  auto res = client_.Get("/command/?get_return_mode");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    try {
      float tmp = std::stof(response);
      return_mode = static_cast<InnoMultipleReturnMode>(static_cast<int32_t>(tmp));
    } catch (const std::exception& e) {
      SY_LOG_ERROR("Failed to parse return mode response: [%s]", response.c_str());
      return false;
    }
    return true;
  }
  return false;
}

inline bool HttpClient::get_attribute(const std::string& attribute_name, std::string& attribute_value) {
  std::string url = "/command/?get_" + attribute_name;
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    attribute_value = std::string(res->body.begin(), res->body.end());
    return true;
  }
  return false;
}

inline bool HttpClient::set_lidar_reboot() {
  auto res = client_.Get("/command/?set_reboot=1");
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::set_pcs_enabled(int32_t pcs_enabled) {
  if (pcs_enabled != 0 && pcs_enabled != 1) {
    SY_LOG_ERROR("pcs_enabled should be 0 or 1");
    return false;
  }
  std::string url = "/command/?set_enabled=" + std::to_string(pcs_enabled);
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::set_reflectance_mode(InnoReflectanceMode reflectance_mode) {
  std::string url = "/command/?set_reflectance_mode=" + std::to_string(static_cast<int32_t>(reflectance_mode));
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::set_return_mode(InnoMultipleReturnMode return_mode) {
  std::string url = "/command/?set_return_mode=" + std::to_string(static_cast<int32_t>(return_mode));
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::set_falcon_ring_id_table(int32_t falcon_ring_id_table) {
  if (falcon_ring_id_table != 0 && falcon_ring_id_table !=1) {
    SY_LOG_ERROR("falcon_ring_id_table should be 0 or 1");
    return false;
  }
  std::string url = "/command/?set_ring_id_table=" + std::to_string(falcon_ring_id_table);
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::set_attribute(const std::string& attribute_name, const std::string& attribute_value) {
  std::string url = "/command/?set_" + attribute_name + "=" + attribute_value;
  auto res = client_.Get(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::get_value_from_response(const std::string& response, const std::string start_key,
                                     const std::string end_key, std::string& value) {
  size_t start = response.find(start_key);
  if (start != std::string::npos) {
    start += start_key.length();
    size_t end = response.find(end_key, start);
    if (end != std::string::npos) {
      value = response.substr(start, end - start);
      return true;
    }
  }
  return false;
}

}  // namespace seyond
