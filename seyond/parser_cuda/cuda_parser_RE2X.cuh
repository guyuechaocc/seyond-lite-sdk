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
#include <seyond/parser/parser_RE2X.hpp>
#include <seyond/parser_cuda/cuda_member_check.cuh>

namespace seyond {

// Define structures for RE2X parser
struct RE2XRawChannelPoint {
  uint32_t radius;
  uint16_t refl;
  uint8_t is_2nd_return;
  uint8_t firing;
  uint8_t reserved[2];
};

struct RE2XRawBlockHeader {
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
__device__ void calculateRe2xAnglesDevice(
    const uint8_t* hv_table, int p_angle, int facet, int set_num,
    int32_t* h_angles_out, int32_t* v_angles_out);

template<typename T_PointOutput>
__global__ void re2xDecodeKernel(
    seyond::RE2XRawBlockHeader* d_headers, uint32_t block_number,
    seyond::RE2XRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    uint8_t* d_hv_table, uint8_t* d_nps_adjustment,
    T_PointOutput* d_output_points, uint32_t* d_output_count);

namespace seyond {

template <typename T_PointCloud>
class RE2XCudaParser : public CudaParser<T_PointCloud> {
  public:
    explicit RE2XCudaParser(const ParserParam& param);
    ~RE2XCudaParser() = default;
    bool isPreferPacketItem(uint32_t item_type) override;
    void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
    bool isTablePacketItem(uint32_t item_type, size_t size) override;
    void initTableItem(const uint8_t* table, size_t size) override;
    void cudaDecodePacketData() override;

  private:
    void initCorrections();

    InnoBlockAngles hv_table_[kPolygonMaxFacets][kPolygonTableSize][RE2XMaxSetNumber][kMaxReceiverInSet];
    InnoBlockAngles angles[RE2XChannelNumber];
    int8_t nps_adjustment_[kHTableSize][kXYZSize];
    std::unique_ptr<CudaMemManager<RE2XRawBlockHeader, RE2XRawChannelPoint, typename T_PointCloud::PointT>> cuda_mem_manager_ptr_;
};

// Template implementations
template <typename T_PointCloud>
RE2XCudaParser<T_PointCloud>::RE2XCudaParser(const ParserParam& param)
    : CudaParser<T_PointCloud>(param) {
  initCorrections();
  this->setHVTableFromFile();
  cuda_mem_manager_ptr_ = std::make_unique<CudaMemManager<RE2XRawBlockHeader, RE2XRawChannelPoint, typename T_PointCloud::PointT>>();
  cuda_mem_manager_ptr_->init();
  cuda_mem_manager_ptr_->setTransformParam(this->param_.transform_param, this->param_.coordinate_system);
}

template <typename T_PointCloud>
bool RE2XCudaParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_ROBINE2X_ITEM_TYPE_COMPACT_POINTCLOUD;
}

template <typename T_PointCloud>
bool RE2XCudaParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_ROBINE2X_TYPE_ANGLEHV_TABLE;
}

template <typename T_PointCloud>
void RE2XCudaParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const RE2XDataPacket* pkt = reinterpret_cast<const RE2XDataPacket*>(packet);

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

  if (!cuda_mem_manager_ptr_->checkCapacity(pkt->item_number, RE2XChannelNumber * return_number)) {
    return;
  }

  // Store return_number in cuda_mem_manager_ptr_ for use in CUDA kernel
  cuda_mem_manager_ptr_->return_number_ = return_number;

  // Generic
  const RE2XBlock *block =
      reinterpret_cast<const RE2XBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(RE2XDataPacket));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const RE2XBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    RE2XRawBlockHeader &raw_block_header = cuda_mem_manager_ptr_->headers_[cuda_mem_manager_ptr_->block_number_];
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

    for (uint32_t ch = 0; ch < RE2XChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        const RE2XCoChannelPoint &pt = block->points[ch + (m << kInnoCompactChannelNumberBit)];

        RE2XRawChannelPoint &raw_channel_point = cuda_mem_manager_ptr_->points_[cuda_mem_manager_ptr_->point_number_];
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
void RE2XCudaParser<T_PointCloud>::cudaDecodePacketData() {
  // 1. Call copyToDevice to transfer data from host to device
  cuda_mem_manager_ptr_->copyToDevice();

  // 2. Get device pointers
  seyond::RE2XRawBlockHeader* d_headers;
  seyond::RE2XRawChannelPoint* d_points;
  seyond::TransformParam* d_transform_param;
  int32_t* d_coordinate_system;
  uint8_t* d_hv_table;
  uint8_t* d_nps_adjustment;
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
  re2xDecodeKernel<typename T_PointCloud::PointT><<<gridSize, blockSize>>>(
      d_headers, block_number,
      d_points, point_number, return_number,
      d_transform_param, d_coordinate_system,
      d_hv_table, d_nps_adjustment,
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
void RE2XCudaParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
  size_t expected_size = sizeof(RE2XDataPacket) + sizeof(InnoAngleHVTableHeader) + sizeof(hv_table_) + 512;
  if (table != nullptr && size < expected_size) {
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

  using RE2XAnglehvTable =
      InnoBlockAngles(&)[kPolygonMaxFacets][kPolygonTableSize][RE2XMaxSetNumber][kMaxReceiverInSet];
  RE2XAnglehvTable temp_table = reinterpret_cast<RE2XAnglehvTable>(
      *const_cast<uint8_t *>(table + sizeof(RE2XDataPacket) + sizeof(InnoAngleHVTableHeader)));

  for (int i = 0; i < kPolygonMaxFacets; i++) {
    for (int j = 0; j < kPolygonTableSize; j++) {
      for (int k = 0; k < RE2XMaxSetNumber; k++) {
        for (int l = 0; l < kMaxReceiverInSet; l++) {
          hv_table_[i][j][k][l] = temp_table[i][j][k][l];
        }
      }
    }
  }

  // Flatten the hv_table_ and nps_adjustment_ to 1D vectors for CUDA memory transfer
  std::vector<uint8_t> hv_table_flat;
  hv_table_flat.resize(sizeof(hv_table_));
  std::memcpy(hv_table_flat.data(), this->hv_table_, sizeof(hv_table_));

  std::vector<uint8_t> nps_adjustment_flat;
  nps_adjustment_flat.resize(sizeof(nps_adjustment_));
  std::memcpy(nps_adjustment_flat.data(), this->nps_adjustment_, sizeof(nps_adjustment_));
  cuda_mem_manager_ptr_->initializeTables(hv_table_flat, nps_adjustment_flat);
}

template <typename T_PointCloud>
void RE2XCudaParser<T_PointCloud>::initCorrections() {
  memset(nps_adjustment_, 0, sizeof(nps_adjustment_));
  for (uint32_t h = 0; h < kHRobinTableEffeHalfSize * 2 + 1; h++) {
    for (uint32_t xyz = 0; xyz < kXYZSize; xyz++) {
      double k = robinE2X_kInnoPs2Nps[xyz][h];
      double u = k;  // * 0.001 / kAdjustmentUnitInMeterRobin_;
      double q = std::floor(u + 0.5);
      nps_adjustment_[h][xyz] = static_cast<int8_t>(q);
    }
  }
}

}  // namespace seyond

// CUDA kernel implementations
__device__ void calculateRe2xAnglesDevice(
    const uint8_t* hv_table, int p_angle, int facet, int set_num,
    int32_t* h_angles_out, int32_t* v_angles_out) {
    
    using namespace seyond;
    
    using HVTable4D = InnoBlockAngles[kPolygonMaxFacets][kPolygonTableSize][RE2XMaxSetNumber][kMaxReceiverInSet];
    HVTable4D& table = *reinterpret_cast<HVTable4D*>(const_cast<uint8_t*>(hv_table));

    int polygon_mod = p_angle;
    int facet_num = facet;
    int set_num_val = set_num;
    int h_offset_total = polygon_mod - kPolygonMinAngle;
    if (h_offset_total < 0) {
        h_offset_total = 0;
    }

    int h_idx = h_offset_total >> kEncoderTableShift;
    int h_offset = h_offset_total & kEncoderTableMask;
    int h_offset2 = kEncoderTableStep - h_offset;

    if (h_idx > signed(kPolygonTableSize - 2)) {
        h_idx = kPolygonTableSize - 2;
    }

    InnoBlockAngles *b11, *b12;
    b11 = &table[facet_num][h_idx][set_num_val][0];
    for (uint32_t r = 0; r < RE2XChannelNumber; r++, b11++) {
        b12 = b11 + RE2XMaxSetNumber * RE2XChannelNumber;

        int32_t temp;
        temp = b11->h_angle * h_offset2 + b12->h_angle * h_offset;
        h_angles_out[r] = temp >> kEncoderTableShift;

        temp = b11->v_angle * h_offset2 + b12->v_angle * h_offset;
        v_angles_out[r] = temp >> kEncoderTableShift;
    }
}

template<typename T_PointOutput>
__global__ void re2xDecodeKernel(
    seyond::RE2XRawBlockHeader* d_headers, uint32_t block_number,
    seyond::RE2XRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    uint8_t* d_hv_table, uint8_t* d_nps_adjustment,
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
    seyond::RE2XRawChannelPoint point = d_points[thread_idx];
    
    // Extract header data for this block
    seyond::RE2XRawBlockHeader header = d_headers[block_idx];
    
    // Calculate angles for this block
    int32_t h_angles[RE2XChannelNumber];
    int32_t v_angles[RE2XChannelNumber];
    calculateRe2xAnglesDevice(d_hv_table, header.p_angle, header.facet, header.scan_id, h_angles, v_angles);
    
    // Get channel and multi-return index
    uint32_t ch = point_in_block / return_number;
    uint32_t m = point_in_block % return_number;
    
    // Skip if channel out of range
    if (ch >= RE2XChannelNumber) {
        return;
    }
    
    // FOV filtering
    float h_angle_deg = static_cast<float>(h_angles[ch]) / kInnoAngleUnitPerDegree;
    if (h_angle_deg < static_cast<float>(RE2XFovTopLeftAngle) / kInnoAngleUnitPerDegree || 
        h_angle_deg > static_cast<float>(RE2XFovTopRightAngle) / kInnoAngleUnitPerDegree) {
        return;  // Outside FOV
    }
    
    // Skip if no echo
    if (point.radius == 0) {
        return;
    }
    
    // Calculate scan ID
    uint32_t scan_id = header.scan_id * RE2XChannelNumber + ch;

    // Calculate Cartesian coordinates
    float h_angle_rad = h_angle_deg * M_PI / 180.0;
    float v_angle_deg = static_cast<float>(v_angles[ch]) / kInnoAngleUnitPerDegree;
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
    
    // NPS adjustment
    if (point.radius > 0) {
        // Cast the nps_adjustment table to the correct format
        const int8_t (*robin_nps_adjustment)[kXYZSize] = 
            reinterpret_cast<const int8_t (*)[kXYZSize]>(d_nps_adjustment);
        
        int h_angle = h_angles[ch] + (kHRobinTableEffeHalfSize << kTableShift);
        int h_index = h_angle >> kTableShift;
        
        h_index = h_index & (kHTableSize - 1);
        if (h_index > kHTableSize - 2) {
            h_index = kHTableSize - 2;
        }
        
        int h_offset = h_angle & kTableMask;
        int h_offset2 = kTableStep - h_offset;
        
        float adj[3];
        for (int k_idx = 0; k_idx < 3; k_idx++) {
            double u = robin_nps_adjustment[h_index][k_idx];
            double v = robin_nps_adjustment[h_index + 1][k_idx];
            double t_adj = u * h_offset2 + v * h_offset + kTableHalfStep;
            int w_int = static_cast<int>(t_adj) >> kTableShift;
            double w = static_cast<double>(w_int);
            adj[k_idx] = static_cast<float>(w * 0.001);  // kAdjustmentUnitInMeterRobin_
        }
        
        x += adj[0];
        y += adj[1];
        z += adj[2];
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
    gpu::setRing(output_point, static_cast<uint16_t>(scan_id));
    gpu::setScanId(output_point, static_cast<uint16_t>(scan_id));
    gpu::setScanIdx(output_point, header.scan_idx);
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
