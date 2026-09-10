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

#include <iostream>
#include <string>
#include <thread>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>

int main(int argc, char **argv) {
  seyond::CmdParser cmd_parser(argc, argv);
  std::string usage = "usage: " + std::string(argv[0]) + " [options] ...\n" + "options:\n" +
                      "-l, --lidar-ip     lidar source ip (default:172.168.1.10)\n" +
                      "-p, --lidar-port   lidar source port (default:8010, range: 1-65535)\n" +
                      "-f, --pcap-file    pcap file\n" +
                      "-r, --raw-file     raw file\n" +
                      "-t, --hv-table     hv table file\n" +
                      "-h, --help         help";
  std::string value;
  seyond::DriverParam param;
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
  if (cmd_parser.getOptionValue("--pcap-file", "-f", value)) {
    param.source_param.pcap_file = value;
  }
  if (cmd_parser.getOptionValue("--raw-file", "-r", value)) {
    param.source_param.raw_file = value;
  }
  if (cmd_parser.getOptionValue("--hv-table", "-t", value)) {
    param.parser_param.hv_table_file = value;
  }
  param.config.enable_message_callback = true;

  // (1) Set log level and callback
  seyond::Logger::getInstance().setLogLevel(seyond::LogLevel::LOG_LEVEL_DEBUG);
  seyond::Logger::getInstance().setDefaultLogCallback();
  // seyond::Logger::getInstance().setLogFile("./demo.log");

  // (2) Create the driver
  seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> driver;

  // (3) Initialize the driver with the parameters
  if (!driver.init(param)) {
    return -1;
  }

  // (4) Start the driver
  driver.start();

  // (5) Get the point cloud data from getPointCloud() and process it
  while (true) {
    auto point_cloud = driver.getPointCloud();
    if (point_cloud.get() != nullptr) {
      auto start_time = std::chrono::system_clock::now();

      SY_LOG_INFO(
          "index: %u, timestamp: %.6f, points num: %u, is_complete: %s, lossed_packets: %u, expected_packets: %u",
          point_cloud->index, point_cloud->timestamp, point_cloud->pointsNum(),
          point_cloud->is_complete ? "true" : "false", point_cloud->lossed_packets, point_cloud->expected_packets);

      // TODO(user): Process the point cloud data here

      // Ensure the processing time is not too long
      auto end_time = std::chrono::system_clock::now();
      auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
      if (processing_time > 100) {
        SY_LOG_WARN("Processing point cloud took too long: %ld ms", processing_time);
      }

      driver.freePointCloud(point_cloud);
    } else if (driver.isSourceExitRecv()) {
      SY_LOG_INFO("Source exit");  // file ended
      break;
    }
  }
  return 0;
}
