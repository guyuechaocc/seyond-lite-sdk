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
#include <seyond/thirdparty/json.hpp>
using json = nlohmann::json;

#include <string>
#include <vector>
#include <thread>
#include <chrono>

#include <seyond/common/driver_param.hpp>
#include <seyond/log/log.hpp>

namespace seyond {
class HttpClient {
 public:
  explicit HttpClient(const DriverParam& param);

  ~HttpClient() = default;

  bool getPcsStatus(int32_t& pcs_enabled);
  bool getAngleHVTable(std::vector<uint8_t>& buffer);
  bool getUdpConfig(uint16_t& data_port, uint16_t& status_port, uint16_t& message_port, std::string& multicast_ip,
                        std::string& host_ip);
  bool getLidarVersion(LidarVersion& lidar_version);
  bool getReflectanceMode(InnoReflectanceMode& reflectance_mode);
  bool getReturnMode(InnoMultipleReturnMode& return_mode);
  bool getAttribute(const std::string& attribute_name, std::string& attribute_value);


  bool setLidarReboot();
  bool setPcsEnable(int32_t pcs_enabled);
  bool setReflectanceMode(InnoReflectanceMode reflectance_mode);
  bool setReturnMode(InnoMultipleReturnMode return_mode);
  bool setFalconRingIdTableSend(int32_t falcon_ring_id_table);
  bool setAttribute(const std::string& attribute_name, const std::string& attribute_value);


  bool upgradeFirmware(const std::string& file_path);



 private:
  httplib::Result sendRequest(const char* path);
  bool extractValueFromResponse(const std::string& response, const std::string& start_key,
                               const std::string& end_key, std::string& value);
  bool safeStoi(const std::string& str, int32_t& value);
  static bool isMulticastIp(const std::string& ip);
  httplib::Client client_;
  DriverParam driver_param_;
};

inline HttpClient::HttpClient(const DriverParam& param) :
  client_(param.source_param.source_ip, param.source_param.source_port) {
  driver_param_ = param;
  client_.set_connection_timeout(5);
}

inline httplib::Result HttpClient::sendRequest(const char* path) {
  for (uint32_t i = 0; i <= driver_param_.config.http_request_retry_times; ++i) {
    auto res = client_.Get(path);
    if (res && res->status == 200) {
      return res;
    } else if (res && res->status == 404) {
      SY_LOG_INFO("HTTP GET request to [%s] returned 404 Not Found", path);
      return {};
    }
    if (i == 0) {
      SY_LOG_WARN("HTTP GET request to [%s] failed", path);
    } else {
      SY_LOG_WARN("HTTP GET request to [%s] failed, retrying[%d/%d]...", path, i,
                driver_param_.config.http_request_retry_times);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  return {};
}

inline bool HttpClient::getPcsStatus(int32_t& pcs_enabled) {
  auto res = sendRequest("/command/?get_enabled");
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

inline bool HttpClient::getAngleHVTable(std::vector<uint8_t>& buffer) {
  auto res = sendRequest("/command/?get_anglehv_table");
  if (res && res->status == 200) {
    buffer.assign(res->body.begin(), res->body.end());
    return true;
  }
  return false;
}

inline bool HttpClient::getUdpConfig(uint16_t& data_port, uint16_t& status_port, uint16_t& message_port,
                                  std::string& multicast_ip, std::string& host_ip) {
  auto res = sendRequest("/command/?get_udp_ports_ip");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());

    // if the response is in JSON format, parse it
    if (json::accept(response)) {
      try {
        json json_response = json::parse(response);
        if (json_response["status"] == "Success") {
          data_port = json_response["response"]["data_port"];
          status_port = json_response["response"]["status_port"];
          message_port = json_response["response"]["message_port"];
          std::string dest_ip = json_response["response"]["ip"];
          if (isMulticastIp(dest_ip)) {
            multicast_ip = dest_ip;
            host_ip = json_response["response"]["connected_ip"];
          } else {
            multicast_ip = "";
            host_ip = dest_ip;
          }
        } else {
          SY_LOG_ERROR("Failed to get UDP config: [%s]", response.c_str());
          return false;
        }
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse JSON response for get_udp_ports_ip: [%s]", response.c_str());
        return false;
      }
    } else {
      std::vector<std::string> result;
      std::istringstream iss(response);
      std::string item;
      while (std::getline(iss, item, ',')) {
        result.push_back(item);
      }

      if (result.size() != 5 && result.size() != 6) {
        SY_LOG_ERROR("Unexpected response format for get_udp_ports_ip: [%s]", response.c_str());
        return false;
      }

      int32_t tmp_port;
      if (safeStoi(result[0], tmp_port) && tmp_port >= 0 && tmp_port <= 65535) {
        data_port = static_cast<uint16_t>(tmp_port);
      } else {
        return false;
      }
      if (safeStoi(result[1], tmp_port) && tmp_port >= 0 && tmp_port <= 65535) {
        status_port = static_cast<uint16_t>(tmp_port);
      } else {
        return false;
      }
      if (safeStoi(result[2], tmp_port) && tmp_port >= 0 && tmp_port <= 65535) {
        message_port = static_cast<uint16_t>(tmp_port);
      } else {
        return false;
      }

      if (result.size() == 5) {
        multicast_ip = "";
        host_ip = result[4];  // is dest ip
        if (result[3] == "eth0") {
          // broadcast address
        } else {
          // unicast address
        }

      } else if (result.size() == 6) {
        multicast_ip = result[3];
        host_ip = result[5];
      } else {
        return false;
      }
    }

    return true;
  }
  return false;
}

inline bool HttpClient::getLidarVersion(LidarVersion& lidar_version) {
  std::string tmp_str;
  auto res = sendRequest("/command/?get_sw_version");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    if (json::accept(response)) {
      try {
        json json_response = json::parse(response);
        if (json_response["status"] == "Success") {
          lidar_version.software_version = json_response["response"]["sw_version"];
        } else {
          // continue
          lidar_version.software_version = "none";
        }
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse JSON response for get_sw_version: [%s]", response.c_str());
        return false;
      }
    } else {
      if (extractValueFromResponse(response, "BUILD_TAG: ", "-arm", tmp_str)) {
        lidar_version.software_version = tmp_str;
      } else if (extractValueFromResponse(response, "BUILD_TAG: ", "\n", tmp_str)) {
        lidar_version.software_version = tmp_str;
      } else {
        return false;
      }
    }
  } else {
    // continue
    lidar_version.software_version = "none";
  }
  res = sendRequest("/command/?get_fw_version");
  if (res && res->status == 200) {
    std::string response = std::string(res->body.begin(), res->body.end());
    if (json::accept(response)) {
      try {
        json json_response = json::parse(response);
        if (json_response["status"] == "Success") {
          lidar_version.firmware_version = json_response["response"]["Firmware Version"];
          if (!safeStoi(json_response["response"]["build-seq"], lidar_version.firmware_sequence)) {
            return false;
          }
        } else {
          // continue
          lidar_version.firmware_version = "none";
          lidar_version.firmware_sequence = 0;
        }
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse JSON response for get_fw_version: [%s]", response.c_str());
        return false;
      }
    } else {
      if (response.find("Inno Lidar Client") != std::string::npos) {
        lidar_version.firmware_version = "-";
        lidar_version.firmware_sequence = 0;
        return true;
      }

      if (extractValueFromResponse(response, "Firmware Version: ", "\n", tmp_str)) {
        lidar_version.firmware_version = tmp_str;
      } else {
        return false;
      }

      if (extractValueFromResponse(response, "build-seq: ", "\n", tmp_str)) {
        if (!safeStoi(tmp_str, lidar_version.firmware_sequence)) {
          return false;
        }
      } else {
        return false;
      }
    }

  } else {
    return false;
  }
  return true;
}

inline bool HttpClient::getReflectanceMode(InnoReflectanceMode& reflectance_mode) {
  auto res = sendRequest("/command/?get_reflectance_mode");
  if (res && res->status == 200) {
    std::string content_type = res->get_header_value("Content-Type");
    std::string response = std::string(res->body.begin(), res->body.end());
    if (json::accept(response) && content_type.find("application/json") != std::string::npos) {
      try {
        json json_response = json::parse(response);
        if (json_response["status"] == "Success") {
          reflectance_mode = static_cast<InnoReflectanceMode>(json_response["response"]["reflectance_mode"]);
        } else {
          SY_LOG_ERROR("Failed to get reflectance mode: [%s]", response.c_str());
          return false;
        }
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse JSON response for get_reflectance_mode: [%s]", response.c_str());
        return false;
      }
    } else {
      try {
        float tmp = std::stof(response);
        reflectance_mode = static_cast<InnoReflectanceMode>(static_cast<int32_t>(tmp));
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse reflectance mode response: [%s]", response.c_str());
        return false;
      }
    }
    return true;
  }
  return false;
}

inline bool HttpClient::getReturnMode(InnoMultipleReturnMode& return_mode) {
  auto res = sendRequest("/command/?get_return_mode");
  if (res && res->status == 200) {
    std::string content_type = res->get_header_value("Content-Type");
    std::string response = std::string(res->body.begin(), res->body.end());
    if (json::accept(response) && content_type.find("application/json") != std::string::npos) {
      try {
        json json_response = json::parse(response);
        if (json_response["status"] == "Success") {
          return_mode = static_cast<InnoMultipleReturnMode>(json_response["response"]["return_mode"]);
        } else {
          SY_LOG_ERROR("Failed to get return mode: [%s]", response.c_str());
          return false;
        }
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse JSON response for get_return_mode: [%s]", response.c_str());
        return false;
      }
    } else {
      try {
        float tmp = std::stof(response);
        return_mode = static_cast<InnoMultipleReturnMode>(static_cast<int32_t>(tmp));
      } catch (const std::exception& e) {
        SY_LOG_ERROR("Failed to parse return mode response: [%s]", response.c_str());
        return false;
      }
    }
    return true;
  }
  return false;
}

inline bool HttpClient::getAttribute(const std::string& attribute_name, std::string& attribute_value) {
  std::string url = "/command/?get_" + attribute_name;
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    attribute_value = std::string(res->body.begin(), res->body.end());
    return true;
  }
  return false;
}

inline bool HttpClient::setLidarReboot() {
  auto res = sendRequest("/command/?set_reboot=1");
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::setPcsEnable(int32_t pcs_enabled) {
  if (pcs_enabled != 0 && pcs_enabled != 1) {
    SY_LOG_ERROR("pcs_enabled should be 0 or 1");
    return false;
  }
  std::string url = "/command/?set_enabled=" + std::to_string(pcs_enabled);
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::setReflectanceMode(InnoReflectanceMode reflectance_mode) {
  std::string url = "/command/?set_reflectance_mode=" + std::to_string(static_cast<int32_t>(reflectance_mode));
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::setReturnMode(InnoMultipleReturnMode return_mode) {
  std::string url = "/command/?set_return_mode=" + std::to_string(static_cast<int32_t>(return_mode));
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::setFalconRingIdTableSend(int32_t falcon_ring_id_table) {
  if (falcon_ring_id_table != 0 && falcon_ring_id_table !=1) {
    SY_LOG_ERROR("falcon_ring_id_table should be 0 or 1");
    return false;
  }
  std::string url = "/command/?set_ring_id_table=" + std::to_string(falcon_ring_id_table);
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::setAttribute(const std::string& attribute_name, const std::string& attribute_value) {
  std::string url = "/command/?set_" + attribute_name + "=" + attribute_value;
  auto res = sendRequest(url.c_str());
  if (res && res->status == 200) {
    return true;
  }
  return false;
}

inline bool HttpClient::extractValueFromResponse(const std::string& response, const std::string& start_key,
                                     const std::string& end_key, std::string& value) {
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

inline bool HttpClient::safeStoi(const std::string& str, int32_t& value) {
  try {
    value = std::stoi(str);
    return true;
  } catch (const std::exception& e) {
    SY_LOG_ERROR("Failed to parse integer from string: [%s], error: %s", str.c_str(), e.what());
  }
  return false;
}

inline bool HttpClient::isMulticastIp(const std::string& ip) {
  // IPv4 multicast address range: 224.0.0.0 ~ 239.255.255.255
  size_t dot = ip.find('.');
  if (dot == std::string::npos || dot == 0) {
    return false;
  }
  int32_t first_octet = 0;
  for (size_t i = 0; i < dot; ++i) {
    if (ip[i] < '0' || ip[i] > '9') {
      return false;
    }
    first_octet = first_octet * 10 + (ip[i] - '0');
  }
  return first_octet >= 224 && first_octet <= 239;
}


inline bool HttpClient::upgradeFirmware(const std::string &file_path) {
  SY_LOG_INFO("Starting firmware upload: %s", file_path.c_str());
  std::vector<char> img_data;
  std::ifstream img_file(file_path, std::ios::binary);
  if (!img_file) {
    SY_LOG_ERROR("Failed to open firmware file: %s", file_path.c_str());
    return false;
  }
  img_file.seekg(0, std::ios::end);
  std::streamsize img_size = img_file.tellg();
  img_file.seekg(0, std::ios::beg);
  img_data.resize(img_size);
  if (!img_file.read(img_data.data(), img_size)) {
    SY_LOG_ERROR("Failed to read firmware file: %s", file_path.c_str());
    return false;
  }
  img_file.close();

  httplib::Client cli(driver_param_.source_param.source_ip, 80);

  cli.set_connection_timeout(300, 0);
  cli.set_write_timeout(300, 0);
  cli.set_read_timeout(300, 0);

  httplib::MultipartFormDataItems items = {
      {
        "filetobeuploaded",
        std::string(img_data.begin(), img_data.end()),
        file_path.c_str(),
        "application/octet-stream"
      },
  };
  std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::now();
  auto res = cli.Post("/cgi-bin/firmware_update.cgi", items);
  if (res && res->status == 200) {
    std::chrono::steady_clock::time_point end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::seconds>(end_time - start_time).count();
    SY_LOG_INFO("Firmware upgrade completed in %ld seconds", duration);
    std::string check_str = "Please power cycle to reboot the LIDAR.";
    if (res->body.find(check_str) != std::string::npos) {
      SY_LOG_INFO("Firmware upgrade successful");
    } else {
      SY_LOG_WARN("Firmware upgrade response does not contain expected string: %s", check_str.c_str());
    }
    return true;
  } else {
    SY_LOG_ERROR("An unexpected error occurred during firmware upgrade: %d", static_cast<int32_t>(res.error()));
    if (res) {
      SY_LOG_ERROR("Failed to upgrade firmware, HTTP status: %d", res->status);
    } else {
      SY_LOG_ERROR("Failed to upgrade firmware, no response");
    }
  }
  return false;
}

}  // namespace seyond
