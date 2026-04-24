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

#include <seyond/common/common_header.hpp>
#include <seyond/common/driver_param.hpp>
#include <seyond/parser/math_tables.hpp>

namespace seyond {

template <typename T_PointCloud>
class CudaParser {
 public:
  explicit CudaParser(const ParserParam& const_param);
  virtual ~CudaParser() = default;
  virtual bool isPreferPacketItem(uint32_t item_type) = 0;
  virtual void decodeInnoDataPacket(const uint8_t* packet, size_t size) = 0;
  virtual bool isTablePacketItem(uint32_t item_type, size_t size);
  virtual void initTableItem(const uint8_t* table, size_t size);

  virtual void cudaDecodePacketData() = 0;

  void setHVTableFromFile();

  void getHVTable(std::vector<uint8_t>& table);

  void processInnoDataPacket(const uint8_t* pkt, size_t size);

  void regCallback(const std::function<void()>& cb_publish_frame);

  void resetPointCloud();

  std::shared_ptr<T_PointCloud> point_cloud_;  // accumulated point cloud currently

 protected:
  void checkAndPublishFrame(const uint8_t* packet);

  std::function<void()> cb_publish_frame_;

  MathTables math_tables_;
  ParserParam param_;
  bool is_transform_ = false;
  bool is_started_ = false;
  uint64_t cur_idx_;
  std::vector<uint8_t> hv_table_pkt_;  // hv table packet data

  uint16_t sub_frame_count_ = 0;
};

template <typename T_PointCloud>
CudaParser<T_PointCloud>::CudaParser(const ParserParam& param)
    : param_(param) {
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::setHVTableFromFile() {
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
void CudaParser<T_PointCloud>::getHVTable(std::vector<uint8_t>& table) {
  if (hv_table_pkt_.empty()) {
    return;
  }
  table = hv_table_pkt_;
}

template <typename T_PointCloud>
bool CudaParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return false;
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::regCallback(const std::function<void()>& cb_publish_frame) {
  cb_publish_frame_ = cb_publish_frame;
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::processInnoDataPacket(const uint8_t* pkt, size_t size) {
  decodeInnoDataPacket(pkt, size);
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::resetPointCloud() {
  point_cloud_->points.clear();
  is_started_ = false;
}

template <typename T_PointCloud>
void CudaParser<T_PointCloud>::checkAndPublishFrame(const uint8_t* packet) {
  const CommonPacketHeader* header = reinterpret_cast<const CommonPacketHeader*>(packet);
  bool is_new_frame = false;
  if (!is_started_) {
    point_cloud_->index = header->idx;
    point_cloud_->timestamp = header->common.ts_start_us / 1e6f;
    cur_idx_ = header->idx;
    is_started_ = true;
    is_new_frame = true;
  } else if (header->idx != cur_idx_) {
    // std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::now();
    cudaDecodePacketData();
    // std::chrono::steady_clock::time_point end_time = std::chrono::steady_clock::now();
    // std::chrono::duration<double, std::milli> decoding_time = end_time - start_time;
    // SY_LOG_DEBUG("CUDA decoding time: %f ms", decoding_time.count());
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


__device__ void transformPointDevice(float *x, float *y, float *z, seyond::TransformParam *transform, int32_t *coordinate_system) {

  switch (*coordinate_system) {
    case 0:  // lidar coordinate system
      break;
    case 1:  // right-hand coordinate system
      {
          float temp = *x;
          *x = *z;
          *z = temp;
          *y = -*y;
      }
      break;
    default:
      return;
  }

#ifdef ENABLE_TRANSFORM
  float x_ori = *x;
  float y_ori = *y;
  float z_ori = *z;

  float cosa = cosf(transform->roll);
  float sina = sinf(transform->roll);
  float cosb = cosf(transform->pitch);
  float sinb = sinf(transform->pitch);
  float cosc = cosf(transform->yaw);
  float sinc = sinf(transform->yaw);

  float x_new = cosb * cosc * x_ori + (sina * sinb * cosc - cosa * sinc) * y_ori +
              (sina * sinc + cosa * sinb * cosc) * z_ori + transform->x;
  float y_new = cosb * sinc * x_ori + (cosa * cosc + sina * sinb * sinc) * y_ori +
              (cosa * sinb * sinc - sina * cosc) * z_ori + transform->y;
  float z_new = -sinb * x_ori + sina * cosb * y_ori + cosa * cosb * z_ori + transform->z;

  *x = x_new;
  *y = y_new;
  *z = z_new;
#endif
}
