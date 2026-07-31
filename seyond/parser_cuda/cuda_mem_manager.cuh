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

#include "cuda_runtime_api.h"

#include <memory>
#include <vector>
#include <unordered_map>
#include <mutex>
#include <cstring>

#include <seyond/parser_cuda/cuda_common.cuh>
#include <seyond/common/common_header.hpp>
#include <seyond/common/driver_param.hpp>
#include <seyond/msg/point_types.hpp>


namespace seyond {

static const uint32_t MaxBlockNumber = 100000;
static const uint32_t MaxPointNumber = 900000;

template <typename T_Header, typename T_Point, typename T_OutputPoint>
class CudaMemManager {
 public:
  CudaMemManager() {
    d_headers_ = nullptr;
    d_points_ = nullptr;
    d_hv_table_ = nullptr;
    d_nps_adjustment_table_ = nullptr;
    d_output_points_ = nullptr;
    d_output_count_ = nullptr;
  }
  ~CudaMemManager() {
    cudaSafeFree(d_headers_);
    cudaSafeFree(d_points_);
    cudaSafeFree(d_hv_table_);
    cudaSafeFree(d_nps_adjustment_table_);
    cudaSafeFree(d_output_points_);
    cudaSafeFree(d_output_count_);
  }

  int32_t init(uint32_t block_number = MaxBlockNumber, uint32_t point_number = MaxPointNumber) {
    max_block_number_ = block_number;
    max_point_number_ = point_number;

    headers_.resize(max_block_number_);
    points_.resize(max_point_number_);
    
    // Allocate device memory for headers
    cudaSafeMalloc(d_headers_, sizeof(T_Header) * max_block_number_, -1);
    
    // Allocate device memory for points
    cudaSafeMalloc(d_points_, sizeof(T_Point) * max_point_number_, -1);

    // Allocate device memory for transform parameters
    cudaSafeMalloc(d_transform_param_, sizeof(TransformParam), -1);

    // Allocate device memory for coordinate system
    cudaSafeMalloc(d_coordinate_system_, sizeof(int32_t), -1);
    
    // Allocate device memory for output_points
    cudaSafeMalloc(d_output_points_, sizeof(T_OutputPoint) * max_point_number_, -1);
    
    // Allocate device memory for output count
    cudaSafeMalloc(d_output_count_, sizeof(uint32_t), -1);
    
    // Initialize output count to 0
    uint32_t initial_count = 0;
    CUDAMemcpy(d_output_count_, &initial_count, sizeof(uint32_t), cudaMemcpyHostToDevice, -1);
    
    return 0;
  }

  void getDevicePointers(T_Header** d_headers, T_Point** d_points,
                         TransformParam** d_transform_param, int32_t** d_coordinate_system,
                         uint8_t** d_hv_table,
                         uint8_t** d_nps_adjustment_table, T_OutputPoint** d_output_points, uint32_t** d_output_count) {
    *d_headers = d_headers_;
    *d_points = d_points_;
    *d_transform_param = d_transform_param_;
    *d_coordinate_system = d_coordinate_system_;
    *d_hv_table = d_hv_table_;
    *d_nps_adjustment_table = d_nps_adjustment_table_;
    *d_output_points = d_output_points_;
    *d_output_count = d_output_count_;
  }

  int32_t setTransformParam(const TransformParam& transform_param, int32_t& coordinate_system) {
    CUDAMemcpy(d_transform_param_, &transform_param, sizeof(TransformParam), cudaMemcpyHostToDevice, -1);
    CUDAMemcpy(d_coordinate_system_, &coordinate_system, sizeof(int32_t), cudaMemcpyHostToDevice, -1);
    return 0;
  }

  int32_t initializeTables(const std::vector<uint8_t>& hv_table, const std::vector<uint8_t>& nps_adjustment_table) {
    hv_table_ = hv_table;
    nps_adjustment_table_ = nps_adjustment_table;

    if (!hv_table.empty()) {
      cudaSafeMalloc(d_hv_table_, sizeof(uint8_t) * hv_table_.size(), -1);
      CUDAMemcpy(d_hv_table_, hv_table_.data(), sizeof(uint8_t) * hv_table_.size(), cudaMemcpyHostToDevice, -1);
    } 
    
    if (!nps_adjustment_table.empty()) {
      cudaSafeMalloc(d_nps_adjustment_table_, sizeof(uint8_t) * nps_adjustment_table_.size(), -1);
      CUDAMemcpy(d_nps_adjustment_table_, nps_adjustment_table_.data(), 
                 sizeof(uint8_t) * nps_adjustment_table_.size(), cudaMemcpyHostToDevice, -1);
    }

    return 0;
  }

  bool checkCapacity(uint32_t requested_blocks, uint32_t points_per_block) {
    if (requested_blocks + block_number_ > max_block_number_ ||
        requested_blocks * points_per_block + point_number_ > max_point_number_) {
      SY_LOG_ERROR("Requested blocks exceed maximum capacity: %u requested, %u available, %u points per block",
                   requested_blocks, max_block_number_ - block_number_, points_per_block);
      return false;
    }
    return true;
  }

  int32_t copyToDevice() {
    if (block_number_ > max_block_number_ || point_number_ > max_point_number_) {
      SY_LOG_ERROR("Too much data to copy to device: %zu headers, %zu points", block_number_, point_number_);
      return -1;
    }

    // Copy headers_ to device memory
    if (!headers_.empty()) {
      CUDAMemcpy(d_headers_, headers_.data(), sizeof(T_Header) * block_number_, cudaMemcpyHostToDevice, -1);
    }

    // Copy points_ to device memory
    if (!points_.empty()) {
      CUDAMemcpy(d_points_, points_.data(), sizeof(T_Point) * point_number_, cudaMemcpyHostToDevice, -1);
      output_point_number_ = 0;
      CUDAMemcpy(d_output_count_, &output_point_number_, sizeof(uint32_t), cudaMemcpyHostToDevice, -1);
    }
    return 0;
  }

  int32_t copyToHost(std::vector<T_OutputPoint>& output_points) {
    if (point_number_ > 0) {
      CUDAMemcpy(&output_point_number_, d_output_count_, sizeof(uint32_t), cudaMemcpyDeviceToHost, -1);
      output_points.resize(output_point_number_);
      CUDAMemcpy(output_points.data(), d_output_points_, sizeof(T_OutputPoint) * output_point_number_,
                 cudaMemcpyDeviceToHost, -1);
    }
    return 0;
  }

 public:
  std::vector<T_Header> headers_;
  std::vector<T_Point> points_;

  uint32_t block_number_ = 0;
  uint32_t point_number_ = 0;
  uint32_t return_number_ = 1;

  uint32_t output_point_number_ = 0;

 private:
  uint32_t max_block_number_ = 0;
  uint32_t max_point_number_ = 0;

  // host data
  std::vector<uint8_t> hv_table_;
  std::vector<uint8_t> nps_adjustment_table_;

  // device data
  T_Header* d_headers_;
  T_Point* d_points_;
  seyond::TransformParam* d_transform_param_;
  int32_t* d_coordinate_system_;
  uint8_t* d_hv_table_;
  uint8_t* d_nps_adjustment_table_;
  T_OutputPoint* d_output_points_;
  uint32_t* d_output_count_;
};

} // namespace seyond
