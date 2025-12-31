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

#include <seyond/parser/parser.hpp>
#include <seyond/correction/nps_adjustment.hpp>
#include <seyond/msg/member_check.hpp>

namespace seyond {

#pragma pack(push, 1)

typedef struct {
  InnoCommonHeader common;

  /* 12 bytes */
  uint64_t idx;     /* frame index, start from 0                     */
  uint16_t sub_idx; /* sub-frame index, start from 0 for every frame */
  uint16_t sub_seq; /* sequence of InnoDataPacket, start from 0     */

  /* 10 byte */
  /* type in enum InnoItemType, each type uses independent global idx */
  uint32_t type : 8;
  uint32_t item_number : 24; /* max 4 * 1024 * 1024               */
  uint16_t item_size;        /* max 65535, 0 means variable size  */
  uint32_t topic;            /* reserved                          */

  /* 2 bytes */
  uint16_t scanner_direction : 1;  /* 0: top->bottom, 1: bottom->top          */
  uint16_t use_reflectance : 1;    /* 0: intensity mode, 1: reflectance mode  */
  uint16_t multi_return_mode : 3;  /* ... */
  uint16_t confidence_level : 2;   /* 0: no confidence, 3: higest             */
  uint16_t is_last_sub_frame : 1;  /* 1: the last sub frame of a frame        */
  uint16_t is_last_sequence : 1;   /* 1: the last piece of a sub frame        */
  uint16_t has_tail : 1;           /* has additional tail struct after points */
  uint16_t frame_sync_locked : 1;  /* 1: frame sync has locked                */
  uint16_t is_first_sub_frame : 1; /* 1: the first sub frame of a frame      */
  uint16_t last_four_channel : 1;
  uint16_t long_distance_mode : 1; /* lidar work in long distance mode,only for falconk */
  uint16_t reserved_flag : 2;      /* all 0 */

  /* 4 bytes */
  int16_t roi_h_angle; /* configured ROI in InnoAngleUnit */
  int16_t roi_v_angle;
} FKDataPacket;

typedef struct {
  InnoCommonHeader common;

  /* 12 bytes */
  uint64_t idx;         /* frame index, start from 0                     */
  uint16_t sub_idx;     /* sub-frame index, start from 0 for every frame */
  uint16_t sub_seq;     /* sequence of InnoDataPacket, start from 0     */

  /* 10 byte */
  /* type in enum InnoItemType, each type uses independent global idx */
  uint32_t type :8;
  uint32_t item_number :24;        /* max 4 * 1024 * 1024               */
  uint16_t item_size;              /* max 65535, 0 means variable size  */
  uint32_t topic;                  /* reserved                          */

  /* 2 bytes */
  uint16_t scanner_direction :1; /* 0: top->bottom, 1: bottom->top          */
  uint16_t use_reflectance   :1; /* 0: intensity mode, 1: reflectance mode  */
  uint16_t multi_return_mode :3; /* ... */
  uint16_t confidence_level  :2; /* 0: no confidence, 3: higest             */
  uint16_t is_last_sub_frame :1; /* 1: the last sub frame of a frame        */
  uint16_t is_last_sequence  :1; /* 1: the last piece of a sub frame        */
  uint16_t has_tail :1;          /* has additional tail struct after points */
  uint16_t frame_sync_locked :1; /* 1: frame sync has locked                */
  uint16_t is_first_sub_frame :1; /* 1: the first sub frame of a frame      */
  uint16_t last_four_channel :1;
  uint16_t long_distance_mode : 1; /* lidar work in long distance mode,only for falconk */
  uint16_t reserved_flag : 2; /* all 0 */

  /* 4 bytes */
  int16_t roi_h_angle;           /* configured ROI in InnoAngleUnit */
  int16_t roi_v_angle;
  /* The output from the FalconK LiDAR does not include the extend_reserved field, which is
                                  inserted by the client SDK */
  uint32_t extend_reserved[4];
} FKDataPacketV2;

typedef struct {
  /* horizontal angle, 0 is straight forward, right is positive,
     unit is kRadPerInnoAngleUnit rad, range (-PI to PI) */
  int16_t h_angle;
  /* vertical angle, 0 is the horizon, up is positive,
     unit is kRadPerInnoAngleUnit rad, range (-PI to PI) */
  int16_t v_angle;
  /* relative timestamp (to ts_start_us) in 10us, 0-655,350us */
  uint16_t ts_10us;
  uint16_t scan_idx;     /* point idx within the scan line */
  uint16_t scan_id: 9;   /* id of the scan line */
  // real angle is h_angle + h_angle_diff_1
  int64_t h_angle_diff_1: 9;
  int64_t h_angle_diff_2: 10;
  int64_t h_angle_diff_3: 11;
  // real angle is v_angle + v_angle_diff_1 + kVAngleDiffBase * channel
  int64_t v_angle_diff_1: 8;  // 196 + [-128, 127]
  int64_t v_angle_diff_2: 9;  // 392 + [-256, 255]
  int64_t v_angle_diff_3: 9;  // 588 + [-256, 255]
  /*   0: in sparse region
    0x01: in vertical slow region
    0x11: in center ROI */
  uint64_t in_roi: 2;
  uint64_t facet: 3;
  uint64_t reserved_flags: 2; /* all 0 */
} InnoBlockHeader;

typedef struct {
  /* distance in distance unit, distance unit:1/200m, long_distance unit 1/100m */
  uint32_t radius : 17;
  uint32_t refl: 8;        /* reflectance, 1-254, 255 means a reflector     */
                           /* or intensity, also 1-254 & 255=reflector      */
  uint32_t is_2nd_return: 1; /* 0: 1st return, 1: 2nd return                */
  uint32_t type: 2;        /* 0: normal, 1: ground, 2: fog                  */
  uint32_t elongation: 4;
} InnoChannelPoint;

typedef struct {
  InnoBlockHeader header;
  InnoChannelPoint points[0];
} InnoBlock;

#pragma pack(pop)

static const uint32_t FKChannelNumber = kInnoChannelNumber;
static const uint32_t InnoFrameDirectionMax = 2;
static const uint32_t kMaxScanLinePerFrame = 64;

template <typename T_PointCloud>
class FalconKParser : public Parser<T_PointCloud> {
 public:
  explicit FalconKParser(const ParserParam& param);
  ~FalconKParser() = default;
  bool isPreferPacketItem(uint32_t item_type) override;
  void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
  bool isTablePacketItem(uint32_t item_type, size_t size) override;
  void initTableItem(const uint8_t* table, size_t size) override;

 private:
  void initCorrections();
  void calculateAngles(const InnoBlockHeader& block_header);
  void decodeInnoDataPacketV2(const uint8_t* packet, size_t size);

  InnoBlockAngles angles[FKChannelNumber];
  int16_t v_angle_offset_[FKChannelNumber];
  int8_t nps_adjustment_[kVTableSize][kHTableSize][FKChannelNumber][kXZSize];
  bool ring_id_table_inited_ = false;
  uint16_t ring_id_table_[InnoFrameDirectionMax][kMaxScanLinePerFrame][FKChannelNumber];
};

template <typename T_PointCloud>
FalconKParser<T_PointCloud>::FalconKParser(const ParserParam& param)
    : Parser<T_PointCloud>(param) {
  initCorrections();
  memset(ring_id_table_, 0, sizeof(ring_id_table_));
}

template <typename T_PointCloud>
bool FalconKParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD;
}

template <typename T_PointCloud>
bool FalconKParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_FALCON_RING_ID_TABLE;
}

template <typename T_PointCloud>
void FalconKParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const FKDataPacket* pkt = reinterpret_cast<const FKDataPacket*>(packet);

  if (pkt->item_number * pkt->item_size + sizeof(FKDataPacketV2) == size) {
    decodeInnoDataPacketV2(packet, size);
    return;
  }

  double current_ts_start_ = pkt->common.ts_start_us / 1e6f;

  if (!this->is_started_) {
    this->point_cloud_->index = pkt->idx;
    this->point_cloud_->timestamp = current_ts_start_;
    this->cur_idx_ = pkt->idx;
    this->is_started_ = true;
  } else if (pkt->idx != this->cur_idx_) {
    this->cb_publish_frame_();
    this->point_cloud_->index = pkt->idx;
    this->point_cloud_->timestamp = current_ts_start_;
    this->cur_idx_ = pkt->idx;
  }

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

  // Falcon K
  const InnoBlock *block =
      reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(FKDataPacket));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    // get angles
    calculateAngles(block->header);

    for (uint32_t ch = 0; ch < FKChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        const InnoChannelPoint &pt = block->points[ch + (m << kInnoChannelNumberBit)];

        // no echo
        if (pt.radius == 0) {
          continue;
        }

        float x;
        float y;
        float z;
        float h_angle;
        float v_angle;

        h_angle = static_cast<double>(angles[ch].h_angle) / kInnoAngleUnitPerDegree;
        v_angle = static_cast<double>(angles[ch].v_angle) / kInnoAngleUnitPerDegree;

        double distance = pt.radius * kMeterPerInnoDistanceUnit200;
        double t;
        if (angles[ch].v_angle >= 0) {
          t = distance * this->math_tables_.cos(angles[ch].v_angle);
          x = distance * this->math_tables_.sin(angles[ch].v_angle);
        } else {
          t = distance * this->math_tables_.cos(-angles[ch].v_angle);
          x = -distance * this->math_tables_.sin(-angles[ch].v_angle);
        }
        if (angles[ch].h_angle >= 0) {
          y = t * this->math_tables_.sin(angles[ch].h_angle);
          z = t * this->math_tables_.cos(angles[ch].h_angle);
        } else {
          y = -t * this->math_tables_.sin(-angles[ch].h_angle);
          z = t * this->math_tables_.cos(-angles[ch].h_angle);
        }

        // falcon nps adjustment
        if (pt.radius > 0) {
          uint32_t v = angles[ch].v_angle / 512;
          uint32_t h = angles[ch].h_angle / 512;
          v += kVTableEffeHalfSize;
          h += kHTableEffeHalfSize;
          // avoid index out-of-bound
          v = v & (kVTableSize - 1);
          h = h & (kHTableSize - 1);
          int8_t *addr_x = &nps_adjustment_[v][h][ch][0];
          int8_t *addr_z = addr_x + 1;
          double x_adj = *addr_x * 0.0025;  // kAdjustmentUnitInMeter_;
          double z_adj = *addr_z * 0.0025;  // kAdjustmentUnitInMeter_;

          x += x_adj;
          z += z_adj;
        }

        this->transformPoint(x, y, z);
        typename T_PointCloud::PointT point;
        setX(point, x);
        setY(point, y);
        setZ(point, z);
        setHAngle(point, h_angle);
        setVAngle(point, v_angle);
        setRadius(point, distance);
        setIntensity(point, pt.refl);
        setRing(point, block->header.scan_id);
        setScanId(point, block->header.scan_id);
        if (ring_id_table_inited_) {
          uint16_t rid = ring_id_table_[pkt->scanner_direction][block->header.scan_id][ch];
          setRing(point, rid);
          setScanId(point, rid);
        }
        setScanIdx(point, block->header.scan_idx);
        setFacet(point, block->header.facet);
        setChannel(point, ch);
        setInRoi(point, block->header.in_roi);
        setElongation(point, pt.elongation);
        setIs2ndReturn(point, pt.is_2nd_return);
        setMultiReturn(point, m);
        setConfidenceLevel(point, pkt->confidence_level);
        setTimestamp(point, block->header.ts_10us / 1e5 + current_ts_start_);
        this->point_cloud_->points.emplace_back(point);
      }
    }
  }
}

template <typename T_PointCloud>
void FalconKParser<T_PointCloud>::calculateAngles(const InnoBlockHeader &block_header) {
  angles[0].h_angle = block_header.h_angle;
  angles[0].v_angle = block_header.v_angle;
  angles[1].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_1);
  angles[1].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_1) + v_angle_offset_[1];
  angles[2].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_2);
  angles[2].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_2) + v_angle_offset_[2];
  angles[3].h_angle = block_header.h_angle + static_cast<int16_t>(block_header.h_angle_diff_3);
  angles[3].v_angle = block_header.v_angle + static_cast<int16_t>(block_header.v_angle_diff_3) + v_angle_offset_[3];
}

template <typename T_PointCloud>
void FalconKParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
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
  ring_id_table_inited_ = true;
}

template <typename T_PointCloud>
void FalconKParser<T_PointCloud>::initCorrections() {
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

template <typename T_PointCloud>
void FalconKParser<T_PointCloud>::decodeInnoDataPacketV2(const uint8_t* packet, size_t size) {
  const FKDataPacketV2* pkt = reinterpret_cast<const FKDataPacketV2*>(packet);

  double current_ts_start_ = pkt->common.ts_start_us / 1e6f;

  if (!this->is_started_) {
    this->point_cloud_->index = pkt->idx;
    this->point_cloud_->timestamp = current_ts_start_;
    this->cur_idx_ = pkt->idx;
    this->is_started_ = true;
  } else if (pkt->idx != this->cur_idx_) {
    this->cb_publish_frame_();
    this->point_cloud_->index = pkt->idx;
    this->point_cloud_->timestamp = current_ts_start_;
    this->cur_idx_ = pkt->idx;
  }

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

  // Falcon K
  const InnoBlock *block =
      reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(FKDataPacketV2));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const InnoBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    // get angles
    calculateAngles(block->header);


    int32_t roi = block->header.in_roi == 3 ? (1 << 2) : 0;
    for (uint32_t ch = 0; ch < FKChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        const InnoChannelPoint &pt = block->points[ch + (m << kInnoChannelNumberBit)];

        // no echo
        if (pt.radius == 0) {
          continue;
        }

        float x;
        float y;
        float z;
        float h_angle;
        float v_angle;

        h_angle = static_cast<double>(angles[ch].h_angle) / kInnoAngleUnitPerDegree;
        v_angle = static_cast<double>(angles[ch].v_angle) / kInnoAngleUnitPerDegree;
        double distance = pt.radius * kMeterPerInnoDistanceUnit200;
        double t;
        if (angles[ch].v_angle >= 0) {
          t = distance * this->math_tables_.cos(angles[ch].v_angle);
          x = distance * this->math_tables_.sin(angles[ch].v_angle);
        } else {
          t = distance * this->math_tables_.cos(-angles[ch].v_angle);
          x = -distance * this->math_tables_.sin(-angles[ch].v_angle);
        }
        if (angles[ch].h_angle >= 0) {
          y = t * this->math_tables_.sin(angles[ch].h_angle);
          z = t * this->math_tables_.cos(angles[ch].h_angle);
        } else {
          y = -t * this->math_tables_.sin(-angles[ch].h_angle);
          z = t * this->math_tables_.cos(-angles[ch].h_angle);
        }

        // falcon nps adjustment
        if (pt.radius > 0) {
          uint32_t v = angles[ch].v_angle / 512;
          uint32_t h = angles[ch].h_angle / 512;
          v += kVTableEffeHalfSize;
          h += kHTableEffeHalfSize;
          // avoid index out-of-bound
          v = v & (kVTableSize - 1);
          h = h & (kHTableSize - 1);
          int8_t *addr_x = &nps_adjustment_[v][h][ch][0];
          int8_t *addr_z = addr_x + 1;
          double x_adj = *addr_x * 0.0025;  // kAdjustmentUnitInMeter_;
          double z_adj = *addr_z * 0.0025;  // kAdjustmentUnitInMeter_;

          x += x_adj;
          z += z_adj;
        }

        this->transformPoint(x, y, z);
        typename T_PointCloud::PointT point;
        setX(point, x);
        setY(point, y);
        setZ(point, z);
        setHAngle(point, h_angle);
        setVAngle(point, v_angle);
        setRadius(point, distance);
        setIntensity(point, pt.refl);
        setRing(point, block->header.scan_id);
        setScanId(point, block->header.scan_id);
        if (ring_id_table_inited_) {
          uint16_t rid = ring_id_table_[pkt->scanner_direction][block->header.scan_id][ch];
          setRing(point, rid);
          setScanId(point, rid);
        }
        setScanIdx(point, block->header.scan_idx);
        setFacet(point, block->header.facet);
        setChannel(point, ch);
        setInRoi(point, roi);
        setElongation(point, pt.elongation);
        setIs2ndReturn(point, pt.is_2nd_return);
        setMultiReturn(point, m);
        setConfidenceLevel(point, pkt->confidence_level);
        setTimestamp(point, block->header.ts_10us / 1e5 + current_ts_start_);
        this->point_cloud_->points.emplace_back(point);
      }
    }
  }
}

}  // namespace seyond
