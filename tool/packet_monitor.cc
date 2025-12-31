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
#include <signal.h>

#include <iostream>
#include <string>
#include <thread>
#include <fstream>
#include <atomic>
#include <chrono>

#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>
#include <seyond/log/log.hpp>
#include <seyond/common/version.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/utils/cmd_parser.hpp>


seyond::DriverParam param;
uint32_t frame_number = 0;
uint64_t expected_idx = 0;
uint32_t packet_count = 0;
uint32_t window_size = 30;
double latency_total = 0.0;
double max_latency = 0.0;
double min_latency = (std::numeric_limits<double>::max)();
double hz = 0.0;
int32_t bins = 5;
int32_t timeout = -1;
std::chrono::system_clock::time_point start_time;
std::vector<double> latencies;

std::chrono::system_clock::time_point last_current_time;
std::atomic<uint16_t> last_sub_seq(0);

std::chrono::system_clock::time_point hz_start_time;
std::chrono::system_clock::time_point hz_end_time;

// frame scan time
double last_packet_time = 0.0;
double last_frame_time = 0.0;
double total_scan_time = 0.0;
uint32_t scan_frame_number = 0;

// packet loss rate
int32_t cur_start_sub_seq = -1;
uint64_t received_packets_count = 0;
uint64_t total_expected_packets_count = 0;

std::mutex mutex;
uint64_t window_points_num = 0;
uint64_t pointcloud_frame_number = 0;

std::atomic<bool> force_stop(false);
bool is_first_print = true;

// record log
bool record_log = false;
std::ofstream log_file;

void histogram(int bins) {
  std::vector<int> hist(bins, 0);
  double min_value = (std::numeric_limits<double>::max)();
  double max_value = 0;

  for (const auto &latency : latencies) {
    if (latency < min_value) {
      min_value = latency;
    }
    if (latency > max_value) {
      max_value = latency;
    }
  }

  float bin_size = static_cast<float>(max_value - min_value) / bins;

  for (const auto &latency : latencies) {
    int bin_index = static_cast<int>((latency - min_value) / bin_size);
    if (bin_index >= 0 && bin_index < bins) {
      hist[bin_index]++;
    }
  }

  for (int i = 0; i < bins; ++i) {
    double bin_start = min_value + i * bin_size;
    double bin_end = min_value + (i + 1) * bin_size;
    double percentage = static_cast<double>(hist[i]) / latencies.size() * 100;
    SY_LOG_INFO("Bin %d: [%6.3f, %6.3f) - Count: %5.2f%%", i, bin_start, bin_end, percentage);
  }
}

void print_status(uint16_t sub_seq) {
  std::string record_info;
  record_info += seyond::getTimestampNow();
  record_info += ",";
  if (is_first_print) {
    is_first_print = false;
    std::cout << "\033[2J\033[H";  // Clear the console
    std::cout << "\033[s";         // Save cursor position
  }
  std::cout << "\033[u";  // Restore cursor position
  std::cout << "\033[J";  // Clear the console from the cursor down
  SY_LOG_INFO("=================== Packet Monitor V%s ===================", seyond::getDriverVersion().c_str());
  SY_LOG_INFO("Source Type: %s", seyond::sourceTypeToStr(param.source_type).c_str());
  SY_LOG_INFO("Lidar IP: %s", param.source_param.source_ip.c_str());
  SY_LOG_INFO("Lidar Type: %s", seyond::lidarTypeToStr(param.lidar_type).c_str());
  // AVG Points Per Frame
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (pointcloud_frame_number == 0) {
      pointcloud_frame_number = 1;  // Avoid division by zero
    }
    SY_LOG_INFO("AVG Points Per Frame: %lu", window_points_num / pointcloud_frame_number);
    record_info += std::to_string(window_points_num / pointcloud_frame_number) + ",";
    window_points_num = 0;
    pointcloud_frame_number = 0;
  }

  // HZ
  auto elapsed_time = std::chrono::duration<double>(hz_end_time - hz_start_time).count();
  hz = static_cast<double>(frame_number) / elapsed_time;
  SY_LOG_INFO("Frame HZ: %.3f", hz);
  record_info +=std::to_string(hz) + ",";
  hz_start_time = hz_end_time;

  // AVG Frame Scan Time
  double avg_scan_time = 0.0;
  if (scan_frame_number == 0) {
    scan_frame_number = 1;  // Avoid division by zero
  }
  avg_scan_time = total_scan_time / static_cast<double>(scan_frame_number);
  SY_LOG_INFO("AVG Frame Scan Time: %.3f ms", avg_scan_time);
  record_info += std::to_string(avg_scan_time) + ",";
  total_scan_time = 0.0;
  scan_frame_number = 0;

  // Packet Loss Rate
  if (sub_seq < cur_start_sub_seq || cur_start_sub_seq == 0) {
    if (cur_start_sub_seq == 0) {
      total_expected_packets_count += sub_seq;
    } else {
      total_expected_packets_count += 65536 - cur_start_sub_seq + sub_seq;
    }
    cur_start_sub_seq = sub_seq;
  }

  total_expected_packets_count += sub_seq - cur_start_sub_seq;
  cur_start_sub_seq = sub_seq;
  double packet_loss_rate =
      1.0 - static_cast<double>(received_packets_count) / static_cast<double>(total_expected_packets_count + 1);
  SY_LOG_INFO("Total Packet Loss Rate: %.4f%% [%lu/%lu]", packet_loss_rate * 100, received_packets_count,
              total_expected_packets_count + 1);
  record_info += std::to_string(packet_loss_rate * 100) + "% [" +
                 std::to_string(received_packets_count) + "/" + std::to_string(total_expected_packets_count + 1) +
                 "],";

  // Latency statistics
  if (seyond::isOnlineSource(param.source_type) || param.source_type == seyond::SourceType::PCAP_FILE) {
    double avg_latency = latency_total / packet_count;
    if (avg_latency > 1e3) {
      SY_LOG_WARN("Please ensure the time synchronization is correctly set");
    }
    SY_LOG_INFO("Packet Latency AVG: %.3f ms, MAX: %.3f ms, MIN: %.3f ms", avg_latency, max_latency, min_latency);
    record_info += std::to_string(avg_latency) + "," +
                   std::to_string(max_latency) + "," + std::to_string(min_latency) + "\n";
    if (record_log) {
      log_file << record_info;
      log_file.flush();
    }
    histogram(bins);
  }
  frame_number = 0;
  packet_count = 0;
  latency_total = 0.0;
  max_latency = 0.0;
  min_latency = (std::numeric_limits<double>::max)();
  latencies.clear();
  SY_LOG_INFO("=============================================================");
}

void quality_monitor(const uint8_t* buf, size_t size) {
  if (force_stop) {
    return;
  }

  seyond::CommonPacketHeader *header = reinterpret_cast<seyond::CommonPacketHeader*>(const_cast<uint8_t*>(buf));

  uint64_t idx = header->idx;
  uint16_t sub_seq = header->sub_seq;
  last_sub_seq = sub_seq;
  if (expected_idx == 0) {
    if (seyond::isOnlineSource(param.source_type)) {
      expected_idx = idx + 1;
    } else {
      expected_idx = idx;  // For pcap file or raw file, we start with the first packet
      hz_start_time = std::chrono::system_clock::now();
    }
    SY_LOG_INFO("Received first packet with idx: %u, start with expected_idx: %u", idx, expected_idx);
  }
  if (idx < expected_idx) {
    hz_start_time = std::chrono::system_clock::now();  // init first frame start time
    if (idx + 3 < expected_idx) {
      static int32_t misorder_count = 0;
      misorder_count += 1;
      if (misorder_count > 3) {
        SY_LOG_WARN("Lidar may be rebooted, reset to initial state");
        is_first_print = true;
        misorder_count = 0;
        cur_start_sub_seq = -1;
        received_packets_count = 0;
        total_expected_packets_count = 0;
        expected_idx = 0;
        frame_number = 0;
        scan_frame_number = 0;
        total_scan_time = 0.0;
        window_points_num = 0;
        pointcloud_frame_number = 0;
        packet_count = 0;
        latency_total = 0.0;
        max_latency = 0.0;
        min_latency = (std::numeric_limits<double>::max)();
        latencies.clear();
      }
    }
    return;
  }

  received_packets_count++;

  if (cur_start_sub_seq == -1) {
    cur_start_sub_seq = sub_seq;
  }

  if (sub_seq < cur_start_sub_seq || cur_start_sub_seq == 0) {
    if (cur_start_sub_seq == 0) {
      total_expected_packets_count += sub_seq;
    } else {
      total_expected_packets_count += 65536 - cur_start_sub_seq + sub_seq;
    }
    cur_start_sub_seq = sub_seq;
  }

  if (idx != expected_idx) {
    expected_idx = idx;
    frame_number++;
    hz_end_time = std::chrono::system_clock::now();
    if (frame_number == 1) {
      // nothing to do
    } else {
      total_scan_time += (last_packet_time - last_frame_time);
      scan_frame_number++;
    }
    last_frame_time = header->common.ts_start_us / 1e3;
  }


  auto current_time = std::chrono::system_clock::now();
  double timestamp = header->common.ts_start_us / 1e3;  // Convert microseconds to milliseconds
  last_packet_time = timestamp;
  double latency = 0.0;
  if (param.source_type == seyond::SourceType::PCAP_FILE) {
    // Use topic field to record latency in microseconds
    latency = static_cast<double>(header->topic) / 1e3;  // Convert microseconds to milliseconds
  } else {
    latency =
        std::chrono::duration_cast<std::chrono::milliseconds>(current_time.time_since_epoch()).count() - timestamp;
  }
  packet_count++;
  latency_total += latency;
  latencies.emplace_back(latency);
  if (latency > max_latency) {
    max_latency = latency;
  }
  if (latency < min_latency) {
    min_latency = latency;
  }

  if (frame_number == window_size) {
    print_status(sub_seq);
  }
}

static void shutdown_callback(int sig) {
  force_stop = true;
  print_status(last_sub_seq);
  SY_LOG_INFO("Ctrl-C received, shutting down...");
  if (record_log) {
    log_file.close();
  }
  exit(0);
}

int main(int argc, char **argv) {
  seyond::CmdParser cmd_parser(argc, argv);
  std::string usage = "usage: " + std::string(argv[0]) + " [options] ...\n" + "options:\n" +
                      "-l, --lidar-ip     lidar source ip (default:172.168.1.10)\n" +
                      "-p, --lidar-port   lidar source port (default:8010, range: 1-65535)\n" +
                      "-w, --window-size  window size (default:30)\n" +
                      "-f, --pcap-file    pcap file\n" +
                      "-r, --raw-file     raw file\n" +
                      "-m, --max-speed    max speed, no speed control\n" +
                      "-s, --sniff        sniff packets from interface, requires root privileges\n" +
                      "-t, --timeout      source timeout in seconds (default: -1)\n" +
                      "-b, --bins         latency histogram bins (default: 5)\n" +
                      "-o, --output-file  output log to file\n" +
                      "-h, --help         help";
  std::string value;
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
  if (cmd_parser.getOptionValue("--window-size", "-w", value)) {
    int32_t tmp_window_size = std::stoi(value);
    if (tmp_window_size <= 0) {
      window_size = (std::numeric_limits<uint32_t>::max)();
    } else {
      window_size = static_cast<uint32_t>(tmp_window_size);
    }
  }
  if (cmd_parser.getOptionValue("--pcap-file", "-f", value)) {
    param.source_param.pcap_file = value;
  }
  if (cmd_parser.getOptionValue("--raw-file", "-r", value)) {
    param.source_param.raw_file = value;
  }

  if (cmd_parser.hasOption("--max-speed", "-m")) {
    param.source_param.speed_control = false;
  }

  if (cmd_parser.hasOption("--sniff", "-s")) {
    param.source_type = seyond::SourceType::PCAP_ONLINE;
  }

  if (cmd_parser.getOptionValue("--timeout", "-t", value)) {
    timeout = std::stoi(value);
    if (timeout > 0) {
      window_size = -1;
    }
  }

  if (cmd_parser.getOptionValue("--bins", "-b", value)) {
    int32_t tmp_bins = std::stoi(value);
    if (tmp_bins > 0) {
      bins = tmp_bins;
    }
  }

  if (cmd_parser.hasOption("--output-file", "-o")) {
    record_log = true;
  }

  if (cmd_parser.hasOption("--use-vlan", "-v")) {
    param.source_param.use_vlan = true;
  }

  param.source_param.file_loop = false;

  seyond::Logger::getInstance().setDefaultLogCallback(true);

  seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> driver;
  if (!driver.init(param)) {
    return -1;
  }

  if (record_log) {
    std::string file_name = "./packet_monitor_log_";
    auto now = std::chrono::system_clock::now().time_since_epoch();
    uint64_t ms = std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    file_name += std::to_string(ms);
    file_name += ".csv";
    log_file.open(file_name, std::ios::out);
    if (!log_file.is_open()) {
      SY_LOG_ERROR("Failed to open log file: %s", value.c_str());
      return -1;
    }
    std::string record_info_header =
        "timestamp,avg_points,hz,avg_scan_time(ms),packet_loss_rate,latency_avg(ms),latency_max(ms),latency_min(ms)\n";
    log_file << record_info_header;
  }

  signal(SIGINT, shutdown_callback);

  driver.regPacketCallback(quality_monitor);
  driver.start();
  start_time = std::chrono::system_clock::now();
  while (true) {
    auto point_cloud = driver.getPointCloud();
    if (point_cloud.get() != nullptr) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        window_points_num += point_cloud->points_num;
        pointcloud_frame_number++;
      }
      driver.freePointCloud(point_cloud);
    } else if (driver.isSourceExitRecv()) {
      print_status(last_sub_seq);
      SY_LOG_INFO("Source exit");
      break;
    }
    if (timeout > 0) {
      auto current_time = std::chrono::system_clock::now();
      auto elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
      if (elapsed_seconds >= timeout) {
        force_stop = true;
        print_status(last_sub_seq);
        SY_LOG_INFO("Timeout %d seconds reached, exit", timeout);
        break;
      }
    }
  }
  if (record_log) {
    log_file.close();
  }
  return 0;
}
