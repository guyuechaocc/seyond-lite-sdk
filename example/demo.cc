/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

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

  // (1) Set log level and callback
  seyond::Logger::getInstance().setLogLevel(seyond::LogLevel::LOG_LEVEL_DEBUG);
  seyond::Logger::getInstance().setDefaultLogCallback();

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

      SY_LOG_INFO("index: %u, timestamp: %.6f, points num: %u",
                  point_cloud->index, point_cloud->timestamp, point_cloud->points_num);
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
