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

#include <cstring>
#include <iostream>
#include <thread>
#include <string>
#include <iomanip>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>


#pragma pack(push, 1)
struct PackPcdPoint {
  float x;
  float y;
  float z;
  float radius;
  uint16_t intensity;
  uint16_t scan_id;
  uint16_t scan_idx;
  double timestamp;
};
#pragma pack(pop)

seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> driver;
bool is_ascii = false;

int writeASCII(std::vector<PackPcdPoint> &frame_data, const std::string &pcd_filename) {
  std::ofstream pcd_file(pcd_filename);
  if (!pcd_file.is_open()) {
    SY_LOG_ERROR("Failed to open PCD file: %s", pcd_filename.c_str());
    return -1;
  }

  pcd_file << "# .PCD v0.7 - Point Cloud Data file format\n";
  pcd_file << "VERSION 0.7\n";
  pcd_file << "FIELDS x y z radius intensity scan_id scan_idx timestamp\n";
  pcd_file << "SIZE 4 4 4 4 2 2 2 8\n";
  pcd_file << "TYPE F F F F U U U F\n";
  pcd_file << "COUNT 1 1 1 1 1 1 1 1\n";
  pcd_file << "WIDTH " << frame_data.size() << "\n";
  pcd_file << "HEIGHT 1\n";
  pcd_file << "POINTS " << frame_data.size() << "\n";
  pcd_file << "DATA ascii\n";

  for (const auto &point : frame_data) {
    pcd_file << std::fixed << std::setprecision(3)
              << point.x << " " << point.y << " " << point.z << " "
              << point.radius << " "
              << point.intensity << " "
              << point.scan_id << " "
              << point.scan_idx << " ";
    pcd_file << std::fixed << std::setprecision(6) << point.timestamp << "\n";
  }

  pcd_file.close();
  return 0;
}

int writeBinary(std::vector<PackPcdPoint> &frame_data, const std::string &pcd_filename) {
  std::ofstream pcd_file(pcd_filename, std::ios::binary);
  if (!pcd_file.is_open()) {
    SY_LOG_ERROR("Failed to open PCD file: %s", pcd_filename.c_str());
    return -1;
  }

  pcd_file << "# .PCD v0.7 - Point Cloud Data file format\n";
  pcd_file << "VERSION 0.7\n";
  pcd_file << "FIELDS x y z radius intensity scan_id scan_idx timestamp\n";
  pcd_file << "SIZE 4 4 4 4 2 2 2 8\n";
  pcd_file << "TYPE F F F F U U U F\n";
  pcd_file << "COUNT 1 1 1 1 1 1 1 1\n";
  pcd_file << "WIDTH " << frame_data.size() << "\n";
  pcd_file << "HEIGHT 1\n";
  pcd_file << "POINTS " << frame_data.size() << "\n";
  pcd_file << "DATA binary\n";

  for (const auto &point : frame_data) {
    pcd_file.write(reinterpret_cast<const char *>(&point), sizeof(PackPcdPoint));
  }

  pcd_file.close();
  return 0;
}

void recordPCD(std::vector<PackPcdPoint> &frame_data, double timestamp, std::string &output_dir) {
  std::string pcd_filename = output_dir + std::to_string(timestamp) + ".pcd";
  if (is_ascii) {
    writeASCII(frame_data, pcd_filename);
  } else {
    writeBinary(frame_data, pcd_filename);
  }
  SY_LOG_INFO("Saved PCD file: %s", pcd_filename.c_str());
}

int main(int argc, char **argv) {
  seyond::CmdParser cmd_parser(argc, argv);
  std::string usage = "usage: " + std::string(argv[0]) + " [options] ...\n" + "options:\n" +
                      "-l, --lidar-ip     lidar source ip (default:172.168.1.10)\n" +
                      "-p, --lidar-port   lidar source port (default:8010, range: 1-65535)\n" +
                      "-c, --pcd-type     pcd type (default:binary, binary/ascii)\n" +
                      "-d, --output-dir   output directory for PCD files (default: ./)\n" +
                      "-f, --pcap-file    pcap file\n" +
                      "-r, --raw-file     raw file\n" +
                      "-t, --hv-table     hv table file\n" +
                      "-h, --help         help";
  std::string value;
  std::string output_dir = "./";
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
  if (cmd_parser.getOptionValue("--pcd-type", "-c", value)) {
    if (value == "ascii") {
      is_ascii = true;
    } else if (value == "binary") {
      is_ascii = false;
    } else {
      std::cerr << "Invalid pcd type: " << value << ". Use 'ascii' or 'binary'." << std::endl;
      std::cout << usage << std::endl;
      return -1;
    }
  }
  if (cmd_parser.getOptionValue("--output-dir", "-d", value)) {
    output_dir = value;
    output_dir = output_dir.back() == '/' ? output_dir : output_dir + '/';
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
  param.source_param.file_loop = false;
  param.source_param.speed_control = false;

  seyond::Logger::getInstance().setDefaultLogCallback();

  if (!driver.init(param)) {
    return -1;
  }
  driver.start();

  while (true) {
    auto point_cloud = driver.getPointCloud();
    if (point_cloud.get() != nullptr) {
      std::vector<PackPcdPoint> frame_data;
      for (size_t i = 0; i < point_cloud->pointsNum(); ++i) {
        PackPcdPoint pcd_point;
        pcd_point.x = point_cloud->points[i].x;
        pcd_point.y = point_cloud->points[i].y;
        pcd_point.z = point_cloud->points[i].z;
        pcd_point.radius = point_cloud->points[i].radius;
        pcd_point.intensity = point_cloud->points[i].intensity;
        pcd_point.scan_id = point_cloud->points[i].scan_id;
        pcd_point.scan_idx = point_cloud->points[i].scan_idx;
        pcd_point.timestamp = point_cloud->points[i].timestamp;
        frame_data.emplace_back(pcd_point);
      }
      recordPCD(frame_data, point_cloud->timestamp, output_dir);
      driver.freePointCloud(point_cloud);
    } else if (driver.isSourceExitRecv()) {
      SY_LOG_INFO("Source exit");
      break;
    }
  }
  return 0;
}
