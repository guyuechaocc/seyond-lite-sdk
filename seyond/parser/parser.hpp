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

#include <memory>
#include <string>
#include <vector>
#include <fstream>
#include <utility>
#include <functional>

#ifdef ENABLE_TRANSFORM
// Eigen lib
#include <Eigen/Dense>
#endif

#include <seyond/common/common_header.hpp>
#include <seyond/common/driver_param.hpp>
#include <seyond/parser/math_tables.hpp>

namespace seyond {

template <typename T_PointCloud>
class Parser {
 public:
  explicit Parser(const ParserParam& const_param);
  virtual ~Parser() = default;
  virtual bool isPreferPacketItem(uint32_t item_type) = 0;
  virtual void decodeInnoDataPacket(const uint8_t* packet, size_t size) = 0;
  virtual bool isTablePacketItem(uint32_t item_type, size_t size);
  virtual void initTableItem(const uint8_t* table, size_t size);

  void setHVTableFromFile();

  void getHVTable(std::vector<uint8_t>& table);

  void processInnoDataPacket(const uint8_t* pkt, size_t size);

  void transformPoint(float& x, float& y, float& z);

  void regCallback(const std::function<void()>& cb_publish_frame);

  void resetPointCloud();

  std::shared_ptr<T_PointCloud> point_cloud_;  // accumulated point cloud currently

 protected:
  void checkAndPublishFrame(const uint8_t* packet);

  std::function<void()> cb_publish_frame_;

#ifdef ENABLE_TRANSFORM
  Eigen::Matrix4f trans_;
#endif

  ParserParam param_;
  bool is_transform_ = false;
  bool is_started_ = false;
  uint64_t cur_idx_;
  std::vector<uint8_t> hv_table_pkt_;  // hv table packet data

  uint16_t sub_frame_count_ = 0;
};

template <typename T_PointCloud>
Parser<T_PointCloud>::Parser(const ParserParam& param)
    : param_(param) {
  MathTables::instance();  // initialize math tables
#ifdef ENABLE_TRANSFORM
  Eigen::AngleAxisf current_rotation_x(param_.transform_param.roll, Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf current_rotation_y(param_.transform_param.pitch, Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf current_rotation_z(param_.transform_param.yaw, Eigen::Vector3f::UnitZ());
  Eigen::Translation3f current_translation(param_.transform_param.x, param_.transform_param.y,
                                           param_.transform_param.z);
  trans_ = (current_translation * current_rotation_z * current_rotation_y * current_rotation_x).matrix();
#endif
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::setHVTableFromFile() {
  if (param_.hv_table_file.empty()) {
    return;
  }
  std::ifstream ifs(param_.hv_table_file, std::ios::binary);
  if (!ifs.is_open()) {
    SY_LOG_ERROR("Failed to open hv table file: %s", param_.hv_table_file.c_str());
    return;
  }
  std::string file_content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  // check CRC?
  initTableItem(reinterpret_cast<const uint8_t*>(file_content.data()), file_content.size());
  ifs.close();
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::getHVTable(std::vector<uint8_t>& table) {
  if (hv_table_pkt_.empty()) {
    return;
  }
  table = hv_table_pkt_;
}

template <typename T_PointCloud>
bool Parser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return false;
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::regCallback(const std::function<void()>& cb_publish_frame) {
  cb_publish_frame_ = cb_publish_frame;
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::transformPoint(float& x, float& y, float& z) {
  switch (param_.coordinate_system) {
    case 0:  // lidar coordinate system
      break;
    case 1:  // right-hand coordinate system
      std::swap(x, z);
      y = -y;
      break;
    default:
      return;
  }

#ifdef ENABLE_TRANSFORM
  Eigen::Vector4f target_ori(x, y, z, 1);
  Eigen::Vector4f target_rotate = trans_ * target_ori;
  x = target_rotate(0);
  y = target_rotate(1);
  z = target_rotate(2);
#endif
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::processInnoDataPacket(const uint8_t* pkt, size_t size) {
  decodeInnoDataPacket(pkt, size);
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::resetPointCloud() {
  if (point_cloud_.get() != nullptr) {
    point_cloud_->points.clear();
  }
  is_started_ = false;
}

template <typename T_PointCloud>
void Parser<T_PointCloud>::checkAndPublishFrame(const uint8_t* packet) {
  const CommonPacketHeader* header = reinterpret_cast<const CommonPacketHeader*>(packet);
  bool is_new_frame = false;
  if (!is_started_) {
    point_cloud_->index = header->idx;
    point_cloud_->timestamp = header->common.ts_start_us / 1e6f;
    cur_idx_ = header->idx;
    is_started_ = true;
    is_new_frame = true;
  } else if (header->idx != cur_idx_) {
    cb_publish_frame_();
    point_cloud_->index = header->idx;
    point_cloud_->timestamp = header->common.ts_start_us / 1e6f;
    cur_idx_ = header->idx;
    is_new_frame = true;
  }

  if (is_new_frame) {
    sub_frame_count_ = 1;
    point_cloud_->is_complete = false;
    point_cloud_->expected_packets = header->sub_idx + 1;
    point_cloud_->lossed_packets = point_cloud_->expected_packets - sub_frame_count_;
  } else {
    sub_frame_count_++;
    point_cloud_->expected_packets = header->sub_idx + 1;
    point_cloud_->lossed_packets = point_cloud_->expected_packets - sub_frame_count_;
    if (header->is_last_sub_frame == 1 && point_cloud_->lossed_packets == 0) {
      point_cloud_->is_complete = true;
    }
  }
}

}  // namespace seyond
