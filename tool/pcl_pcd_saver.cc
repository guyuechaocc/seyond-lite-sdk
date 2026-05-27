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

#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>


namespace seyond {

struct EIGEN_ALIGN16 PointXYZIT {
  PCL_ADD_POINT4D;                 // quad-word XYZ
  float intensity;
  double timestamp;
  std::uint16_t scan_id;
  std::uint16_t scan_idx;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW  // ensure proper alignment
};
}  // namespace seyond

POINT_CLOUD_REGISTER_POINT_STRUCT(
    seyond::PointXYZIT,
    (float, x, x)(float, y, y)(float, z, z)
    (float, intensity, intensity)
    (double, timestamp, timestamp)
    (std::uint16_t, scan_id, scan_id)
    (std::uint16_t, scan_idx, scan_idx))

enum PcdType {
  PCD_ASCII,
  PCD_BINARY,
  PCD_PLY,
  PCD_COMPRESS
};

seyond::LidarDriver<seyond::LidarPointCloud<seyond::PointXYZIT>> driver;
PcdType pcd_type = PCD_BINARY;

void recordPCD(pcl::PointCloud<seyond::PointXYZIT> &cloud, double timestamp, std::string &output_dir) {
  std::string pcd_filename = output_dir + std::to_string(timestamp);
  if (pcd_type == PCD_ASCII) {
    pcd_filename += ".pcd";
    pcl::io::savePCDFileASCII(pcd_filename, cloud);
  } else if (pcd_type == PCD_BINARY) {
    pcd_filename += ".pcd";
    pcl::io::savePCDFileBinary(pcd_filename, cloud);
  } else if (pcd_type == PCD_PLY) {
    pcd_filename += ".ply";
    pcl::io::savePLYFileBinary(pcd_filename, cloud);
  } else if (pcd_type == PCD_COMPRESS) {
    pcd_filename += "_compress.pcd";
    pcl::io::savePCDFileBinaryCompressed(pcd_filename, cloud);
  }
  SY_LOG_INFO("Saved PCD file: %s", pcd_filename.c_str());
}

int main(int argc, char **argv) {
  seyond::CmdParser cmd_parser(argc, argv);
  std::string usage = "usage: " + std::string(argv[0]) + " [options] ...\n" + "options:\n" +
                      "-l, --lidar-ip     lidar source ip (default:172.168.1.10)\n" +
                      "-p, --lidar-port   lidar source port (default:8010, range: 1-65535)\n" +
                      "-c, --pcd-type     pcd type (default:binary, binary/ascii/ply/compress)\n" +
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
      pcd_type = PCD_ASCII;
    } else if (value == "binary") {
      pcd_type = PCD_BINARY;
    } else if (value == "ply") {
      pcd_type = PCD_PLY;
    } else if (value == "compress") {
      pcd_type = PCD_COMPRESS;
    } else {
      std::cerr << "Invalid pcd type: " << value << ". Use 'ascii', 'binary', 'ply' or 'compress'." << std::endl;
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
      pcl::PointCloud<seyond::PointXYZIT>::Ptr cloud(new pcl::PointCloud<seyond::PointXYZIT>());
      cloud->width = point_cloud->pointsNum();
      cloud->height = 1;
      cloud->points.resize(point_cloud->pointsNum());
      cloud->points.assign(point_cloud->points.begin(), point_cloud->points.end());
      cloud->is_dense = false;
      recordPCD(*cloud, point_cloud->timestamp, output_dir);
      driver.freePointCloud(point_cloud);
    } else if (driver.isSourceExitRecv()) {
      SY_LOG_INFO("Source exit");
      break;
    }
  }
  return 0;
}
