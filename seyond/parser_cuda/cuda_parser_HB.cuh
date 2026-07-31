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

#include <algorithm>
#include <cstring>
#include <vector>

#include <seyond/parser_cuda/cuda_parser.hpp>
#include <seyond/parser_cuda/cuda_mem_manager.cuh>
#include <seyond/parser/parser_HB.hpp>
#include <seyond/parser_cuda/cuda_member_check.cuh>

namespace seyond {

// Define structures for HB parser
struct HBRawChannelPoint {
  uint32_t radius;
  uint16_t refl;
  uint8_t is_2nd_return;
  uint8_t firing;
  uint8_t reserved[2];
};

struct HBRawBlockHeader {
  double ts_start_us;
  int16_t p_angle;
  int16_t g_angle;
  uint16_t scan_id;
  uint16_t scan_idx;
  uint16_t ts_10us;
  uint8_t facet;
  uint8_t in_roi;
  uint8_t confidence_level;
  uint8_t reserved;
};

}  // namespace seyond

// CUDA kernel function declarations
__device__ void calculateHbAnglesDevice(
    const uint8_t* hv_table, int scan_id, int scan_idx,
    int32_t* h_angles_out, int32_t* v_angles_out);

template<typename T_PointOutput>
__global__ void hbDecodeKernel(
    seyond::HBRawBlockHeader* d_headers, uint32_t block_number,
    seyond::HBRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    uint8_t* d_hv_table,
    T_PointOutput* d_output_points, uint32_t* d_output_count);

namespace seyond {

template <typename T_PointCloud>
class HBCudaParser : public CudaParser<T_PointCloud> {
  public:
    explicit HBCudaParser(const ParserParam& param);
    ~HBCudaParser() = default;
    bool isPreferPacketItem(uint32_t item_type) override;
    void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
    bool isTablePacketItem(uint32_t item_type, size_t size) override;
    void initTableItem(const uint8_t* table, size_t size) override;
    void cudaDecodePacketData() override;

  private:
    void initCorrections();

    InnoBlockAngles hv_table_[192][256];
    InnoBlockAngles angles[HBChannelNumber];
    std::unique_ptr<CudaMemManager<HBRawBlockHeader, HBRawChannelPoint, typename T_PointCloud::PointT>> cuda_mem_manager_ptr_;
};

// Template implementations
template <typename T_PointCloud>
HBCudaParser<T_PointCloud>::HBCudaParser(const ParserParam& param)
    : CudaParser<T_PointCloud>(param) {
  initCorrections();
  this->setHVTableFromFile();
  cuda_mem_manager_ptr_ = std::make_unique<CudaMemManager<HBRawBlockHeader, HBRawChannelPoint, typename T_PointCloud::PointT>>();
  cuda_mem_manager_ptr_->init();
  cuda_mem_manager_ptr_->setTransformParam(this->param_.transform_param, this->param_.coordinate_system);
}

template <typename T_PointCloud>
bool HBCudaParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD;
}

template <typename T_PointCloud>
bool HBCudaParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_HB_ITEM_TYPE_ANGLEHV_TABLE;
}

template <typename T_PointCloud>
void HBCudaParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const HBDataPacket* pkt = reinterpret_cast<const HBDataPacket*>(packet);

  this->checkAndPublishFrame(packet);

  uint32_t unit_size;
  uint32_t return_number;

  switch (pkt->multi_return_mode) {
    case INNO_MULTIPLE_RETURN_MODE_SINGLE:
      unit_size = 42;  // sizeof(InnoCoBlock1);
      return_number = 1;
      break;
    case INNO_MULTIPLE_RETURN_MODE_2_STRONGEST:
    case INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST:
      unit_size = 74;  // sizeof(InnoCoBlock2);
      return_number = 2;
      break;
    default:
      unit_size = 42;
      return_number = 1;
      break;
  }

  if (!cuda_mem_manager_ptr_->checkCapacity(pkt->item_number, HBChannelNumber * return_number)) {
    return;
  }

  // Store return_number in cuda_mem_manager_ptr_ for use in CUDA kernel
  cuda_mem_manager_ptr_->return_number_ = return_number;

  // Generic
  const HBBlock *block =
      reinterpret_cast<const HBBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(HBDataPacket));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const HBBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    HBRawBlockHeader &raw_block_header = cuda_mem_manager_ptr_->headers_[cuda_mem_manager_ptr_->block_number_];
    raw_block_header.ts_start_us = pkt->common.ts_start_us;
    raw_block_header.p_angle = block->header.p_angle;
    raw_block_header.g_angle = block->header.g_angle;
    raw_block_header.scan_id = block->header.scan_id;
    raw_block_header.scan_idx = block->header.scan_idx;
    raw_block_header.ts_10us = block->header.ts_10us;
    raw_block_header.facet = block->header.facet;
    raw_block_header.in_roi = block->header.in_roi;
    raw_block_header.confidence_level = pkt->confidence_level;

    cuda_mem_manager_ptr_->block_number_++;

    for (uint32_t ch = 0; ch < HBChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        const HBCoChannelPoint &pt = block->points[ch + (m << kInnoCompactChannelNumberBit)];

        HBRawChannelPoint &raw_channel_point = cuda_mem_manager_ptr_->points_[cuda_mem_manager_ptr_->point_number_];
        raw_channel_point.radius = pt.radius;
        raw_channel_point.refl = pt.refl;
        raw_channel_point.is_2nd_return = pt.is_2nd_return;
        raw_channel_point.firing = pt.firing;

        cuda_mem_manager_ptr_->point_number_++;
      }
    }
  }
}

template <typename T_PointCloud>
void HBCudaParser<T_PointCloud>::cudaDecodePacketData() {
  // 1. Call copyToDevice to transfer data from host to device
  cuda_mem_manager_ptr_->copyToDevice();

  // 2. Get device pointers
  seyond::HBRawBlockHeader* d_headers;
  seyond::HBRawChannelPoint* d_points;
  seyond::TransformParam* d_transform_param;
  int32_t* d_coordinate_system;
  uint8_t* d_hv_table;
  uint8_t* d_nps_adjustment; // unused for HB, but kept for compatibility
  typename T_PointCloud::PointT* d_output_points;
  uint32_t* d_output_count;
  cuda_mem_manager_ptr_->getDevicePointers(&d_headers, &d_points, &d_transform_param, &d_coordinate_system, &d_hv_table,
                                           &d_nps_adjustment, &d_output_points, &d_output_count);

  // 3. Calculate kernel launch parameters
  uint32_t block_number = cuda_mem_manager_ptr_->block_number_;
  uint32_t point_number = cuda_mem_manager_ptr_->point_number_;
  uint32_t return_number = cuda_mem_manager_ptr_->return_number_;

  // Define grid and block dimensions
  int blockSize = 256;
  int gridSize = (point_number + blockSize - 1) / blockSize;

  // 4. Launch the CUDA kernel to process the data on the GPU
  hbDecodeKernel<typename T_PointCloud::PointT><<<gridSize, blockSize>>>(
      d_headers, block_number,
      d_points, point_number, return_number,
      d_transform_param, d_coordinate_system,
      d_hv_table,
      d_output_points, d_output_count);

  // 5. Synchronize to ensure kernel execution is complete
  // cudaDeviceSynchronize();

  // 6. Copy the processed point cloud data back to host memory
  cuda_mem_manager_ptr_->copyToHost(this->point_cloud_->points);

  // 7. Reset block_number_ and point_number_ for the next packet
  cuda_mem_manager_ptr_->block_number_ = 0;
  cuda_mem_manager_ptr_->point_number_ = 0;
}

template <typename T_PointCloud>
void HBCudaParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
  size_t expected_size = sizeof(HBDataPacket) + sizeof(InnoAngleHVTableHeader) + sizeof(hv_table_) + 512;
  if (table != nullptr && size < sizeof(HBDataPacket) + sizeof(InnoAngleHVTableHeader) + sizeof(hv_table_) + 512) {
    SY_LOG_ERROR("Invalid hv table size: %zu/%zu", size, expected_size);
    return;
  } else {
    if (size > expected_size) {
      SY_LOG_WARN("Init hv table size: %zu/%zu", size, expected_size);
    } else {
      SY_LOG_DEBUG("Init hv table size: %zu/%zu", size, expected_size);
    }
  }

  this->hv_table_pkt_.resize(size);
  std::memcpy(this->hv_table_pkt_.data(), table, size);

  using HBAnglehvTable = InnoBlockAngles(&)[192][256];
  HBAnglehvTable temp_table = reinterpret_cast<HBAnglehvTable>(
      *const_cast<uint8_t *>(table + sizeof(HBDataPacket) + sizeof(InnoAngleHVTableHeader)));

  for (int i = 0; i < 192; i++) {
    for (int j = 0; j < 256; j++) {
      hv_table_[i][j].h_angle = temp_table[i][j].h_angle;
      hv_table_[i][j].v_angle = temp_table[i][j].v_angle;
    }
  }

  // Flatten the hv_table_ to 1D vector for CUDA memory transfer
  std::vector<uint8_t> hv_table_flat;
  hv_table_flat.resize(sizeof(hv_table_));
  std::memcpy(hv_table_flat.data(), this->hv_table_, sizeof(hv_table_));

  std::vector<uint8_t> nps_adjustment_flat; // empty for HB
  cuda_mem_manager_ptr_->initializeTables(hv_table_flat, nps_adjustment_flat);
}

template <typename T_PointCloud>
void HBCudaParser<T_PointCloud>::initCorrections() {
  // nothing to do
}

}  // namespace seyond

// CUDA kernel implementations
__device__ void calculateHbAnglesDevice(
    const uint8_t* hv_table, int scan_id, int scan_idx,
    int32_t* h_angles_out, int32_t* v_angles_out) {
    
    using namespace seyond;
    
    using HVTable2D = InnoBlockAngles[192][256];
    HVTable2D& table = *reinterpret_cast<HVTable2D*>(const_cast<uint8_t*>(hv_table));

    for (uint32_t r = 0; r < HBChannelNumber; r++) {
        h_angles_out[r] = table[scan_id][scan_idx + r].h_angle;
        v_angles_out[r] = table[scan_id][scan_idx + r].v_angle;
    }
}

template<typename T_PointOutput>
__global__ void hbDecodeKernel(
    seyond::HBRawBlockHeader* d_headers, uint32_t block_number,
    seyond::HBRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    uint8_t* d_hv_table,
    T_PointOutput* d_output_points, uint32_t* d_output_count) {
    
    using namespace seyond;
    
    uint32_t thread_idx = blockIdx.x * blockDim.x + threadIdx.x;
    
    if (thread_idx >= point_number) {
        return;  // Out of bounds
    }
    
    // Calculate which block and which point this thread handles
    uint32_t points_per_block = point_number / block_number;  // Assuming equal distribution
    uint32_t block_idx = thread_idx / points_per_block;
    uint32_t point_in_block = thread_idx % points_per_block;
    
    if (block_idx >= block_number) {
        return;  // Out of bounds
    }
    
    // Extract point data
    seyond::HBRawChannelPoint point = d_points[thread_idx];
    
    // Extract header data for this block
    seyond::HBRawBlockHeader header = d_headers[block_idx];
    
    // Calculate angles for this block
    int32_t h_angles[HBChannelNumber];
    int32_t v_angles[HBChannelNumber];
    calculateHbAnglesDevice(d_hv_table, header.scan_id, header.scan_idx, h_angles, v_angles);
    
    // Get channel and multi-return index
    uint32_t ch = point_in_block / return_number;
    uint32_t m = point_in_block % return_number;
    
    // Skip if channel out of range
    if (ch >= HBChannelNumber) {
        return;
    }
    
    // FOV filtering
    float h_angle_deg = static_cast<float>(h_angles[ch]) / kInnoAngleUnitPerDegree;
    float v_angle_deg = static_cast<float>(v_angles[ch]) / kInnoAngleUnitPerDegree;
    if (h_angle_deg < static_cast<float>(HBFovTopLeftAngle) / kInnoAngleUnitPerDegree || 
        h_angle_deg > static_cast<float>(HBFovTopRightAngle) / kInnoAngleUnitPerDegree ||
        v_angle_deg < static_cast<float>(HBFovTopLowAngle) / kInnoAngleUnitPerDegree ||
        v_angle_deg > static_cast<float>(HBFovTopHighAngle) / kInnoAngleUnitPerDegree) {
        return;  // Outside FOV
    }
    
    // Skip if no echo
    if (point.radius == 0) {
        return;
    }

    // Calculate Cartesian coordinates
    float h_angle_rad = h_angle_deg * M_PI / 180.0;
    float v_angle_rad = v_angle_deg * M_PI / 180.0;
    
    float distance = point.radius * kMeterPerInnoDistanceUnit400;
    
    float x, y, z;
    float t;
    if (v_angles[ch] >= 0) {
        t = distance * cosf(v_angle_rad);
        x = distance * sinf(v_angle_rad);
    } else {
        t = distance * cosf(-v_angle_rad);
        x = -distance * sinf(-v_angle_rad);
    }
    if (h_angles[ch] >= 0) {
        y = t * sinf(h_angle_rad);
        z = t * cosf(h_angle_rad);
    } else {
        y = -t * sinf(-h_angle_rad);
        z = t * cosf(-h_angle_rad);
    }
    
    // Transform point
    transformPointDevice(&x, &y, &z, d_transform_param, d_coordinate_system);
    
    // Calculate timestamp
    double timestamp = header.ts_10us / 1e5 + header.ts_start_us / 1e6;
    
    // Output the point
    T_PointOutput output_point;
    
    // Use cuda_member_check setters to write fields conditionally
    gpu::setX(output_point, x);
    gpu::setY(output_point, y);
    gpu::setZ(output_point, z);
    gpu::setHAngle(output_point, h_angle_deg);
    gpu::setVAngle(output_point, v_angle_deg);
    gpu::setRadius(output_point, distance);
    gpu::setIntensity(output_point, point.refl);
    gpu::setRing(output_point, static_cast<uint16_t>(header.scan_id));
    gpu::setScanId(output_point, static_cast<uint16_t>(header.scan_id));
    gpu::setScanIdx(output_point, static_cast<uint16_t>(header.scan_idx + ch));
    gpu::setFacet(output_point, static_cast<uint16_t>(header.facet));
    gpu::setChannel(output_point, static_cast<uint8_t>(ch));
    gpu::setInRoi(output_point, header.in_roi);
    gpu::setIs2ndReturn(output_point, point.is_2nd_return);
    gpu::setMultiReturn(output_point, static_cast<uint16_t>(m));
    gpu::setConfidenceLevel(output_point, static_cast<uint16_t>(header.confidence_level));
    gpu::setTimestamp(output_point, timestamp);

    // Atomically get position in output array and write the point
    unsigned int output_idx = atomicAdd((unsigned int*)d_output_count, 1);
    if (output_idx < point_number) {  // Bounds check
        d_output_points[output_idx] = output_point;
    }
}
