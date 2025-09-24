/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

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
  pcl_viewer_->setCameraPosition(0, 0, -10, 0, -1, 0);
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
      cloud->width = point_cloud->points_num;
      cloud->height = 1;
      cloud->points.resize(cloud->width * cloud->height);
      for (size_t i = 0; i < point_cloud->points_num; ++i) {
        cloud->points[i].x = point_cloud->points[i].x;
        cloud->points[i].y = point_cloud->points[i].y;
        cloud->points[i].z = point_cloud->points[i].z;
        cloud->points[i].intensity = point_cloud->points[i].intensity;
      }
      driver.freePointCloud(point_cloud);
      mex_viewer.lock();
      pcl_viewer_->updatePointCloud<pcl::PointXYZI>(cloud, "seyond");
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
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
  }
  exit_flag = true;
  process_thread.join();
  return 0;
}
