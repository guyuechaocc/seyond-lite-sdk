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
#include <seyond/parser/parser_FK.hpp>
#include <seyond/correction/nps_adjustment.hpp>
#include <seyond/parser_cuda/cuda_member_check.cuh>

namespace seyond {

// Define structures for FK parser
struct FKRawChannelPoint {
  uint32_t radius;
  uint16_t refl;
  uint8_t type;
  uint8_t elongation;
  uint8_t is_2nd_return;
};

struct FKRawBlockHeader {
  double ts_start_us;
  int16_t h_angle;
  int16_t v_angle;
  uint16_t ts_10us;
  uint16_t scan_idx;
  uint16_t scan_id;
  int16_t h_angle_diff_1;
  int16_t h_angle_diff_2;
  int16_t h_angle_diff_3;
  int16_t v_angle_diff_1;
  int16_t v_angle_diff_2;
  int16_t v_angle_diff_3;
  uint8_t in_roi;
  uint8_t facet;
  uint8_t scanner_direction;
  uint8_t confidence_level;
};

}  // namespace seyond

// Forward declaration for CUDA kernels
__device__ void calculateFKAnglesDevice(
    const seyond::FKRawBlockHeader& block_header, seyond::InnoBlockAngles* angles, int16_t* v_angle_offset);

template<typename T_PointOutput>
__global__ void fkDecodeKernel(
    seyond::FKRawBlockHeader* d_headers, uint32_t block_number,
    seyond::FKRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    int8_t* d_nps_adjustment, uint16_t* d_ring_id_table, int8_t* d_ring_id_table_inited,
    T_PointOutput* d_output_points, uint32_t* d_output_count);

namespace seyond {
template <typename T_PointCloud>
class FKCudaParser : public CudaParser<T_PointCloud> {
  public:
    explicit FKCudaParser(const ParserParam& param);
    ~FKCudaParser() = default;
    bool isPreferPacketItem(uint32_t item_type) override;
    void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
    bool isTablePacketItem(uint32_t item_type, size_t size) override;
    void initTableItem(const uint8_t* table, size_t size) override;
    void cudaDecodePacketData() override;

  private:
    void initCorrections();
    void initCudaResources();

    InnoBlockAngles angles[FKChannelNumber];
    int16_t v_angle_offset_[FKChannelNumber];
    int8_t nps_adjustment_[kVTableSize][kHTableSize][FKChannelNumber][kXZSize];
    uint16_t ring_id_table_[InnoFrameDirectionMax][kMaxScanLinePerFrame][FKChannelNumber];
    std::unique_ptr<CudaMemManager<FKRawBlockHeader, FKRawChannelPoint, typename T_PointCloud::PointT>>
        cuda_mem_manager_ptr_;

    uint16_t* d_ring_id_table_;
    int8_t* d_ring_id_table_inited_;
};

// Template implementations
template <typename T_PointCloud>
FKCudaParser<T_PointCloud>::FKCudaParser(const ParserParam& param)
    : CudaParser<T_PointCloud>(param) {
  initCorrections();
  memset(ring_id_table_, 0, sizeof(ring_id_table_));
  cuda_mem_manager_ptr_ =
      std::make_unique<CudaMemManager<FKRawBlockHeader, FKRawChannelPoint, typename T_PointCloud::PointT>>();
  cuda_mem_manager_ptr_->init();
  cuda_mem_manager_ptr_->setTransformParam(this->param_.transform_param, this->param_.coordinate_system);
  initCudaResources();
}

template <typename T_PointCloud>
void FKCudaParser<T_PointCloud>::initCudaResources() {
  cudaSafeMalloc(d_ring_id_table_, sizeof(ring_id_table_));
  cudaSafeMalloc(d_ring_id_table_inited_, sizeof(bool));
  int8_t inited = 0;
  CUDAMemcpy(d_ring_id_table_inited_, &inited, sizeof(int8_t), cudaMemcpyHostToDevice);

  std::vector<uint8_t> hv_table_flat;
  std::vector<uint8_t> nps_adjustment_flat;
  nps_adjustment_flat.resize(sizeof(nps_adjustment_));
  std::memcpy(nps_adjustment_flat.data(), this->nps_adjustment_, sizeof(nps_adjustment_));
  cuda_mem_manager_ptr_->initializeTables(hv_table_flat, nps_adjustment_flat);
}

template <typename T_PointCloud>
bool FKCudaParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD;
}

template <typename T_PointCloud>
bool FKCudaParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_FALCON_RING_ID_TABLE;
}

template <typename T_PointCloud>
void FKCudaParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const FKDataPacket* pkt = reinterpret_cast<const FKDataPacket*>(packet);

  uint32_t v2_offset = 0;
  if (pkt->item_number * pkt->item_size + sizeof(FKDataPacketV2) == size) {
    v2_offset = sizeof(FKDataPacketV2) - sizeof(FKDataPacket);
  }

  this->checkAndPublishFrame(packet);

  uint32_t unit_size;
  uint32_t return_number;

  switch (pkt->multi_return_mode) {
    case INNO_MULTIPLE_RETURN_MODE_SINGLE:
      unit_size = 33;  // sizeof(InnoBlock1);
      return_number = 1;
      break;
    case INNO_MULTIPLE_RETURN_MODE_2_STRONGEST:
    case INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST:
      unit_size = 49;  // sizeof(InnoBlock2);
      return_number = 2;
      break;
    default:
      unit_size = 33;
      return_number = 1;
      break;
  }

  if (!cuda_mem_manager_ptr_->checkCapacity(pkt->item_number, FKChannelNumber * return_number)) {
    return;
  }

  // Store return_number in cuda_mem_manager_ptr_ for use in CUDA kernel
  cuda_mem_manager_ptr_->return_number_ = return_number;

  // Falcon K
  const InnoBlock *block =
      reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(FKDataPacket) + v2_offset);
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    // Store header data in cuda_mem_manager_ptr_ for use in CUDA kernel
    FKRawBlockHeader &raw_block_header = cuda_mem_manager_ptr_->headers_[cuda_mem_manager_ptr_->block_number_];
    raw_block_header.ts_start_us = pkt->common.ts_start_us;
    raw_block_header.h_angle = block->header.h_angle;
    raw_block_header.v_angle = block->header.v_angle;
    raw_block_header.ts_10us = block->header.ts_10us;
    raw_block_header.scan_idx = block->header.scan_idx;
    raw_block_header.scan_id = block->header.scan_id;
    raw_block_header.h_angle_diff_1 = block->header.h_angle_diff_1;
    raw_block_header.h_angle_diff_2 = block->header.h_angle_diff_2;
    raw_block_header.h_angle_diff_3 = block->header.h_angle_diff_3;
    raw_block_header.v_angle_diff_1 = block->header.v_angle_diff_1;
    raw_block_header.v_angle_diff_2 = block->header.v_angle_diff_2;
    raw_block_header.v_angle_diff_3 = block->header.v_angle_diff_3;
    raw_block_header.in_roi = block->header.in_roi;
    raw_block_header.facet = block->header.facet;

    cuda_mem_manager_ptr_->block_number_++;

    for (uint32_t ch = 0; ch < FKChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        const InnoChannelPoint &pt = block->points[ch + (m << kInnoChannelNumberBit)];

        FKRawChannelPoint &raw_channel_point = cuda_mem_manager_ptr_->points_[cuda_mem_manager_ptr_->point_number_];
        raw_channel_point.radius = pt.radius;
        raw_channel_point.refl = pt.refl;
        raw_channel_point.type = pt.type;
        raw_channel_point.elongation = pt.elongation;
        raw_channel_point.is_2nd_return = pt.is_2nd_return;
        cuda_mem_manager_ptr_->point_number_++;
      }
    }
  }
}

template <typename T_PointCloud>
void FKCudaParser<T_PointCloud>::cudaDecodePacketData() {
  // 1. Call copyToDevice to transfer data from host to device
  cuda_mem_manager_ptr_->copyToDevice();

  // 2. Get device pointers
  seyond::FKRawBlockHeader* d_headers;
  seyond::FKRawChannelPoint* d_points;
  seyond::TransformParam* d_transform_param;
  int32_t* d_coordinate_system;
  uint8_t* d_hv_table;  // Unused for FK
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
  fkDecodeKernel<typename T_PointCloud::PointT><<<gridSize, blockSize>>>(
      d_headers, block_number,
      d_points, point_number, return_number,
      d_transform_param, d_coordinate_system,
      reinterpret_cast<int8_t*>(d_nps_adjustment),
      d_ring_id_table_, 
      d_ring_id_table_inited_,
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
void FKCudaParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
  // each Frame will have one ring id table.
  if (table == nullptr) return;
  const FKDataPacket* pkt = reinterpret_cast<const FKDataPacket*>(table);
  uint16_t direction = pkt->scanner_direction;
  const InnoRingIdTable *ring_table =
      reinterpret_cast<const InnoRingIdTable *>(reinterpret_cast<const char *>(pkt) + sizeof(FKDataPacket));
  for (uint16_t sc = 0; sc < 64; sc++) {
    ring_id_table_[direction][sc][0] = ring_table->table[sc * kInnoChannelNumber + 0];
    ring_id_table_[direction][sc][1] = ring_table->table[sc * kInnoChannelNumber + 1];
    ring_id_table_[direction][sc][2] = ring_table->table[sc * kInnoChannelNumber + 2];
    ring_id_table_[direction][sc][3] = ring_table->table[sc * kInnoChannelNumber + 3];
  }
  CUDAMemcpy(d_ring_id_table_, ring_id_table_, sizeof(ring_id_table_), cudaMemcpyHostToDevice);
  int8_t inited = 1;
  CUDAMemcpy(d_ring_id_table_inited_, &inited, sizeof(int8_t), cudaMemcpyHostToDevice);
}

template <typename T_PointCloud>
void FKCudaParser<T_PointCloud>::initCorrections() {
  for (uint32_t i = 0; i < FKChannelNumber; i++) {
    v_angle_offset_[i] = i * 196;  // kInnoFaconVAngleDiffBase = 196
  }

  memset(nps_adjustment_, 0, sizeof(nps_adjustment_));
  static double k_max[2] = {-100, -100};
  static double k_min[2] = {100, 100};

  for (uint32_t v = 0; v < kVTableEffeHalfSize * 2 + 1; v++) {
    for (uint32_t h = 0; h < kHTableEffeHalfSize * 2 + 1; h++) {
      for (uint32_t ich = 0; ich < FKChannelNumber; ich++) {
        for (uint32_t xz = 0; xz < kXZSize; xz++) {
          double k = kInnoPs2Nps[xz][ich][v][h];
          double u = k / 0.0025;  // kAdjustmentUnitInMeter_
          double q = std::floor(u + 0.5);
          nps_adjustment_[v][h][ich][xz] = static_cast<int8_t>(q);
          k_max[xz] = std::max(k_max[xz], k);
          k_min[xz] = std::min(k_min[xz], k);
        }
      }
    }
  }
}

}  // namespace seyond

// CUDA kernel function declarations and implementations
__device__ void calculateFKAnglesDevice(
    const seyond::FKRawBlockHeader& block_header, seyond::InnoBlockAngles* angles, int16_t* v_angle_offset) {
  angles[0].h_angle = block_header.h_angle;
  angles[0].v_angle = block_header.v_angle;
  angles[1].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_1);
  angles[1].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_1) + v_angle_offset[1];
  angles[2].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_2);
  angles[2].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_2) + v_angle_offset[2];
  angles[3].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_3);
  angles[3].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_3) + v_angle_offset[3];
}

template<typename T_PointOutput>
__global__ void fkDecodeKernel(
    seyond::FKRawBlockHeader* d_headers, uint32_t block_number,
    seyond::FKRawChannelPoint* d_points, uint32_t point_number, uint32_t return_number,
    seyond::TransformParam* d_transform_param, int32_t* d_coordinate_system,
    int8_t* d_nps_adjustment, uint16_t* d_ring_id_table, int8_t* d_ring_id_table_inited,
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
    seyond::FKRawChannelPoint point = d_points[thread_idx];
    
    // Extract header data for this block
    seyond::FKRawBlockHeader header = d_headers[block_idx];
    
    // Calculate angles for this block
    InnoBlockAngles angles[FKChannelNumber];
    int16_t v_angle_offset[FKChannelNumber] = {0, 196, 392, 588};  // kInnoFaconVAngleDiffBase * channel
    calculateFKAnglesDevice(header, angles, v_angle_offset);
    
    // Get channel and multi-return index
    uint32_t ch = point_in_block / return_number;
    uint32_t m = point_in_block % return_number;
    
    // Skip if channel out of range
    if (ch >= FKChannelNumber) {
        return;
    }
    
    // Skip if no echo
    if (point.radius == 0) {
        return;
    }
    
    float x, y, z;
    float h_angle, v_angle;

    h_angle = static_cast<double>(angles[ch].h_angle) / kInnoAngleUnitPerDegree;
    v_angle = static_cast<double>(angles[ch].v_angle) / kInnoAngleUnitPerDegree;
    double distance = point.radius * kMeterPerInnoDistanceUnit200;
    double t;
    if (angles[ch].v_angle >= 0) {
      t = distance * cosf(angles[ch].v_angle * kRadPerInnoAngleUnit);
      x = distance * sinf(angles[ch].v_angle * kRadPerInnoAngleUnit);
    } else {
      t = distance * cosf(-angles[ch].v_angle * kRadPerInnoAngleUnit);
      x = -distance * sinf(-angles[ch].v_angle * kRadPerInnoAngleUnit);
    }
    if (angles[ch].h_angle >= 0) {
      y = t * sinf(angles[ch].h_angle * kRadPerInnoAngleUnit);
      z = t * cosf(angles[ch].h_angle * kRadPerInnoAngleUnit);
    } else {
      y = -t * sinf(-angles[ch].h_angle * kRadPerInnoAngleUnit);
      z = t * cosf(-angles[ch].h_angle * kRadPerInnoAngleUnit);
    }

    // falcon nps adjustment
    if (point.radius > 0) {
      uint32_t v = angles[ch].v_angle / 512;
      uint32_t h = angles[ch].h_angle / 512;
      v += kVTableEffeHalfSize;
      h += kHTableEffeHalfSize;
      // avoid index out-of-bound
      v = v & (kVTableSize - 1);
      h = h & (kHTableSize - 1);
      
      // Calculate index into nps adjustment table
      int8_t *addr_x = &d_nps_adjustment[((v * kHTableSize + h) * FKChannelNumber + ch) * kXZSize + 0];
      int8_t *addr_z = addr_x + 1;
      double x_adj = *addr_x * 0.0025;  // kAdjustmentUnitInMeter_;
      double z_adj = *addr_z * 0.0025;  // kAdjustmentUnitInMeter_;

      x += x_adj;
      z += z_adj;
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
    gpu::setHAngle(output_point, h_angle);
    gpu::setVAngle(output_point, v_angle);
    gpu::setRadius(output_point, distance);
    gpu::setIntensity(output_point, point.refl);
    gpu::setRing(output_point, static_cast<uint16_t>(header.scan_id));
    gpu::setScanId(output_point, static_cast<uint16_t>(header.scan_id));
    
    // Apply ring ID table if initialized
    if (*d_ring_id_table_inited == 1) {
      using FKRingIdTable = uint16_t[InnoFrameDirectionMax][kMaxScanLinePerFrame][FKChannelNumber];
      FKRingIdTable& ring_table = *reinterpret_cast<FKRingIdTable*>(d_ring_id_table);
      uint16_t rid = ring_table[header.scanner_direction][header.scan_idx][ch];
      gpu::setRing(output_point, rid);
      gpu::setScanId(output_point, rid);
    }
    
    gpu::setScanIdx(output_point, header.scan_idx);
    gpu::setFacet(output_point, static_cast<uint16_t>(header.facet));
    gpu::setChannel(output_point, static_cast<uint8_t>(ch));
    gpu::setInRoi(output_point, static_cast<uint8_t>(header.in_roi));
    gpu::setElongation(output_point, point.elongation);
    gpu::setIs2ndReturn(output_point, point.is_2nd_return);
    gpu::setMultiReturn(output_point, static_cast<uint16_t>(m));
    gpu::setConfidenceLevel(output_point, header.confidence_level);
    gpu::setTimestamp(output_point, timestamp);

    // Atomically get position in output array and write the point
    unsigned int output_idx = atomicAdd((unsigned int*)d_output_count, 1);
    if (output_idx < point_number) {  // Bounds check
        d_output_points[output_idx] = output_point;
    }
}
