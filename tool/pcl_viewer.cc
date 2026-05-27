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

#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <iostream>
#include <cstring>
#include <thread>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>

seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> driver;
std::shared_ptr<pcl::visualization::PCLVisualizer> pcl_viewer_;
std::mutex mex_viewer;
bool exit_flag = false;

void pclViewerInit() {
  mex_viewer.lock();
  pcl_viewer_ = std::make_shared<pcl::visualization::PCLVisualizer>("SeyondViewer");
  pcl_viewer_->setBackgroundColor(0.0, 0.0, 0.0);
  pcl_viewer_->addCoordinateSystem(0.5);
  pcl_viewer_->initCameraParameters();
  pcl_viewer_->setCameraPosition(-3.52271, 0.0559537, 2.78745, 0.452228, -0.0161753, 0.891756);
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
  pcl_viewer_->addPointCloud<pcl::PointXYZI>(cloud, "seyond");
  pcl_viewer_->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "seyond");
  mex_viewer.unlock();
}

void processPointCloud() {
  while (!exit_flag) {
    auto point_cloud = driver.getPointCloud();
    if (point_cloud.get() != nullptr) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
      cloud->width = point_cloud->pointsNum();
      cloud->height = 1;
      cloud->points.resize(cloud->width * cloud->height);
      for (size_t i = 0; i < point_cloud->pointsNum(); ++i) {
        cloud->points[i].x = point_cloud->points[i].x;
        cloud->points[i].y = point_cloud->points[i].y;
        cloud->points[i].z = point_cloud->points[i].z;
        cloud->points[i].intensity = point_cloud->points[i].intensity;
      }
      driver.freePointCloud(point_cloud);
      mex_viewer.lock();
      pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> point_color_handle(cloud, "intensity");
      pcl_viewer_->updatePointCloud<pcl::PointXYZI>(cloud, point_color_handle, "seyond");
      mex_viewer.unlock();
    } else if (driver.isSourceExitRecv()) {
      SY_LOG_INFO("Source exit");
      break;
    }
  }
}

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

  seyond::Logger::getInstance().setDefaultLogCallback();

  pclViewerInit();
  if (!driver.init(param)) {
    return -1;
  }
  driver.start();
  std::thread process_thread(processPointCloud);
  while (!pcl_viewer_->wasStopped()) {
    mex_viewer.lock();
    pcl_viewer_->spinOnce();
    mex_viewer.unlock();
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  exit_flag = true;
  process_thread.join();
  return 0;
}
