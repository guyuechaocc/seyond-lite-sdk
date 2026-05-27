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

#include <atomic>
#include <iostream>
#include <string>
#include <thread>
#include <fstream>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>


static std::atomic<bool> should_stop{false};
seyond::DriverParam param;
std::ofstream raw_file;
uint64_t frame_count = 0;
uint32_t frame_number = 0;
uint64_t expected_idx = 0;

void record_raw(const uint8_t* buf, size_t size) {
  if (should_stop) {
    return;
  }
  const seyond::CommonPacketHeader *header = reinterpret_cast<const seyond::CommonPacketHeader*>(buf);

  uint64_t idx = header->idx;

  if (expected_idx == 0) {
    if (seyond::isOnlineSource(param.source_type)) {
      expected_idx = idx + 1;
    } else {
      expected_idx = idx;
    }
    SY_LOG_INFO("Received first packet with idx: %" PRIu64 ", start with expected_idx: %" PRIu64 "", idx, expected_idx);
    return;
  }

  if (idx < expected_idx) {
    return;
  }

  if (idx != expected_idx) {
    frame_count++;
    SY_LOG_INFO("Received Frame: %lu", expected_idx);
    if (frame_number > 0 && frame_count >= frame_number) {
      SY_LOG_INFO("Reached the specified frame number(%u), stopping recording", frame_number);
      should_stop = true;
      return;
    } else {
      expected_idx = idx;
    }
  }

  raw_file.write(reinterpret_cast<const char*>(buf), size);
}

int main(int argc, char **argv) {
  seyond::CmdParser cmd_parser(argc, argv);
  std::string usage = "usage: " + std::string(argv[0]) + " [options] ...\n" + "options:\n" +
                      "-l, --lidar-ip     lidar source ip (default:172.168.1.10)\n" +
                      "-p, --lidar-port   lidar source port (default:8010, range: 1-65535)\n" +
                      "-n, --frame-number number of frames to record (default: 0, means no limit)\n" +
                      "-o, --output-file  output raw file (default: ./record.bin)\n" +
                      "-r, --raw-file     raw file\n" +
                      "-f, --pcap-file    pcap file\n" +
                      "-t, --hv-table     hv table file (write to raw file)\n" +
                      "-h, --help         help";
  std::string value;
  std::string output_file = "./record.bin";
  if (cmd_parser.hasOption("--help", "-h")) {
    std::cout << usage << std::endl;
    return 0;
  }
  if (cmd_parser.getOptionValue("--lidar-ip", "-l", value)) {
    param.source_param.source_ip = value;
  } else {
    param.source_param.source_ip = "172.168.1.10";
  }
  if (cmd_parser.getOptionValue("--lidar-port", "-p", value)) {
    param.source_param.source_port = std::stoi(value);
  } else {
    param.source_param.source_port = 8010;
  }
  if (cmd_parser.getOptionValue("--frame-number", "-n", value)) {
    frame_number = std::stoi(value);
  }
  if (cmd_parser.getOptionValue("--output-file", "-o", value)) {
    output_file = value;
  }
  if (cmd_parser.getOptionValue("--raw-file", "-r", value)) {
    param.source_param.raw_file = value;
  }
  if (cmd_parser.getOptionValue("--pcap-file", "-f", value)) {
    param.source_param.pcap_file = value;
  }
  if (cmd_parser.getOptionValue("--hv-table", "-t", value)) {
    param.parser_param.hv_table_file = value;
  }
  param.source_param.file_loop = false;
  param.source_param.speed_control = false;

  seyond::Logger::getInstance().setDefaultLogCallback();

  seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> driver;
  if (!driver.init(param)) {
    return -1;
  }
  raw_file.open(output_file, std::ios::binary);
  if (!raw_file.is_open()) {
    SY_LOG_ERROR("Failed to open raw file: %s", output_file.c_str());
    return -1;
  }

  std::vector<uint8_t> hv_table_content;
  driver.recordHVTable(hv_table_content);
  if (!hv_table_content.empty()) {
    raw_file.write(reinterpret_cast<const char*>(hv_table_content.data()), hv_table_content.size());
  }

  driver.regPacketCallback(record_raw);
  driver.start();
  while (!should_stop) {
    auto point_cloud = driver.getPointCloud();
    if (point_cloud.get() != nullptr) {
      driver.freePointCloud(point_cloud);
    } else if (driver.isSourceExitRecv()) {
      SY_LOG_INFO("Source exit");
      break;
    }
  }
  raw_file.close();
  return 0;
}
