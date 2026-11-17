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

#include <seyond/parser/parser.hpp>
#include <seyond/correction/robin_nps_adjustment.hpp>
#include <seyond/msg/member_check.hpp>

namespace seyond {

#pragma pack(push, 1)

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
} RELTDataPacket;
static_assert(sizeof(RELTDataPacket) == 70, "RELTDataPacket size mismatch");

typedef struct {
  /* polygon angle, 0 is straight forward,
     unit is kRadPerInnoAngleUnit rad, range (-PI to PI) */
  int16_t p_angle;
  int16_t g_angle;
  /* relative timestamp (to ts_start_us) in 10us, 0-655,350us */
  uint16_t ts_10us;
  uint16_t scan_idx;            /* point idx within the scan line */
  uint16_t scan_id : 9;         /* id of the scan line */
  /*   0: in sparse region
  0x01: in vertical slow region
  0x11: in center ROI
  only for falcon  */
  uint16_t in_roi : 2;
  uint16_t facet : 3;
  uint16_t reserved_flags : 2; /* all 0 */
} RELTBlockHeader;
static_assert(sizeof(RELTBlockHeader) == 10, "RELTBlockHeader size mismatch");

typedef struct {
  uint32_t refl : 12;    /* reflectance or intensity robin 1-4095  */
  uint32_t radius : 18;         /* distance in distance unit, distance unit:1/400m, range [0, 655.35m] */
  uint32_t is_2nd_return: 1;    /* RWG: 1: possible dusy point, 0: normal point*/
  uint32_t firing: 1;           /* 0: weak, 1: strong */
} RELTCoChannelPoint;
static_assert(sizeof(RELTCoChannelPoint) == 4, "RELTCoChannelPoint size mismatch");

typedef struct {
  RELTBlockHeader header;
  RELTCoChannelPoint points[0];
} RELTBlock;
static_assert(sizeof(RELTBlock) == 10, "RELTBlock size mismatch");

#pragma pack(pop)

static const uint32_t RELTChannelNumber = kInnoCompactChannelNumber;
static const int32_t RELTMaxSetNumber = 12;
static const uint32_t RELTScanlines = 96;

static const int32_t RELTFovTopLeftAngle = static_cast<int32_t>(-60.0 * kInnoAngleUnitPerDegree);
static const int32_t RELTFovTopRightAngle = static_cast<int32_t>(60.0 * kInnoAngleUnitPerDegree);

const uint8_t robinelite_channel_mapping[96] = {
  1, 17, 33, 48, 64, 80,
  3, 19, 35, 50, 66, 82,
  5, 21, 37, 52, 68, 84,
  7, 23, 39, 54, 70, 86,
  9, 25, 41, 56, 72, 88,
  11, 27, 43, 58, 74, 90,
  13, 29, 45, 60, 76, 92,
  15, 31, 47, 62, 78, 94,
  0, 2, 4, 49, 51, 53,
  6, 8, 10, 55, 57, 59,
  12, 14, 16, 61, 63, 65,
  18, 20, 22, 67, 69, 71,
  24, 26, 28, 73, 75, 77,
  30, 32, 34, 79, 81, 83,
  36, 38, 40, 85, 87, 89,
  42, 44, 46, 91, 93, 95,
};






template <typename T_PointCloud>
class RELTParser : public Parser<T_PointCloud> {
 public:
  explicit RELTParser(const ParserParam& param);
  ~RELTParser() = default;
  bool isPreferPacketItem(uint32_t item_type) override;
  void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
  bool isTablePacketItem(uint32_t item_type, size_t size) override;
  void initTableItem(const uint8_t* table, size_t size) override;

 private:
  void initCorrections();
  void calculateAngles(const RELTBlockHeader& block_header);

  InnoBlockAngles hv_table_[kPolygonMaxFacets][kPolygonTableSize][RELTMaxSetNumber][kMaxReceiverInSet];
  InnoBlockAngles angles[RELTChannelNumber];
  int8_t nps_adjustment_[RELTScanlines][kHTableSize][kXYZSize];
};

template <typename T_PointCloud>
RELTParser<T_PointCloud>::RELTParser(const ParserParam& param)
    : Parser<T_PointCloud>(param) {
  initCorrections();
  this->setHVTableFromFile();
}

template <typename T_PointCloud>
bool RELTParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD;
}

template <typename T_PointCloud>
bool RELTParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_ROBINE_LITE_TYPE_ANGLEHV_TABLE;
}

template <typename T_PointCloud>
void RELTParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const RELTDataPacket* pkt = reinterpret_cast<const RELTDataPacket*>(packet);
  const double current_ts_start_ = pkt->common.ts_start_us / 1e6f;
  const uint16_t pkt_confidence_level = pkt->confidence_level;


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

  const MathTables& math_table = MathTables::instance();

  // Generic
  const RELTBlock *block =
      reinterpret_cast<const RELTBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(RELTDataPacket));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const RELTBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    // get angles
    calculateAngles(block->header);
    const double block_ts = block->header.ts_10us / 1e5 + current_ts_start_;
    const uint16_t block_facet = block->header.facet;
    const uint8_t block_in_roi = block->header.in_roi;
    const uint16_t block_scan_id = block->header.scan_id;
    const uint16_t block_scan_idx = block->header.scan_idx;

    for (uint32_t ch = 0; ch < RELTChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        // inside fov
        if (angles[ch].h_angle < RELTFovTopLeftAngle || angles[ch].h_angle > RELTFovTopRightAngle) {
          continue;
        }

        const RELTCoChannelPoint &pt = block->points[ch + (m << kInnoCompactChannelNumberBit)];

        // no echo
        if (pt.radius == 0) {
          continue;
        }

        int index = (block_scan_id % RELTMaxSetNumber) * RELTChannelNumber + ch;
        uint32_t scan_id = robinelite_channel_mapping[index];  // block->header.facet * tdc_channel_number = 0

        float x;
        float y;
        float z;
        float h_angle;
        float v_angle;

        h_angle = static_cast<double>(angles[ch].h_angle) / kInnoAngleUnitPerDegree;
        v_angle = static_cast<double>(angles[ch].v_angle) / kInnoAngleUnitPerDegree;
        double distance = pt.radius * kMeterPerInnoDistanceUnit400;
        double t;
        if (angles[ch].v_angle >= 0) {
          t = distance * math_table.cos(angles[ch].v_angle);
          x = distance * math_table.sin(angles[ch].v_angle);
        } else {
          t = distance * math_table.cos(-angles[ch].v_angle);
          x = -distance * math_table.sin(-angles[ch].v_angle);
        }
        if (angles[ch].h_angle >= 0) {
          y = t * math_table.sin(angles[ch].h_angle);
          z = t * math_table.cos(angles[ch].h_angle);
        } else {
          y = -t * math_table.sin(-angles[ch].h_angle);
          z = t * math_table.cos(-angles[ch].h_angle);
        }

        // nps adjustment
        if (pt.radius > 0) {
          int8_t(*robin_nps_adjustment)[kHTableSize][kXYZSize];
          robin_nps_adjustment = nps_adjustment_;

          int h_angle_inno = angles[ch].h_angle + (kHRobinTableEffeHalfSize << kTableShift);
          int h_index = h_angle_inno >> kTableShift;

          h_index = h_index & (kHTableSize - 1);
          if (h_index > kHTableSize - 2) {
            h_index = kHTableSize - 2;
          }

          int h_offset = h_angle_inno & kTableMask;
          int h_offset2 = kTableStep - h_offset;

          double adj[3];
          for (int k = 0; k < 3; k++) {
            int u = robin_nps_adjustment[scan_id][h_index][k];
            int v = robin_nps_adjustment[scan_id][h_index + 1][k];
            int t = u * h_offset2 + v * h_offset + kTableHalfStep;
            int w = t >> kTableShift;
            adj[k] = w * 0.001;  // kAdjustmentUnitInMeterRobin_;
          }

          x += adj[0];
          y += adj[1];
          z += adj[2];
        }

        this->transformPoint(x, y, z);
        this->point_cloud_->points.emplace_back();
        auto &point = this->point_cloud_->points.back();
        setX(point, x);
        setY(point, y);
        setZ(point, z);
        setHAngle(point, h_angle);
        setVAngle(point, v_angle);
        setRadius(point, distance);
        setIntensity(point, pt.refl);
        setRing(point, scan_id + (block_scan_id / RELTMaxSetNumber) * 96);
        setScanId(point, scan_id + (block_scan_id / RELTMaxSetNumber) * 96);
        setScanIdx(point, block_scan_idx);
        setFacet(point, block_facet);
        setChannel(point, ch);
        setInRoi(point, block_in_roi);
        setIs2ndReturn(point, pt.is_2nd_return);
        setMultiReturn(point, m);
        setConfidenceLevel(point, pkt_confidence_level);
        setTimestamp(point, block_ts);
      }
    }
  }
}

template <typename T_PointCloud>
void RELTParser<T_PointCloud>::calculateAngles(const RELTBlockHeader &block_header) {
  int polygon_mod = block_header.p_angle;
  int facet_num = block_header.facet;
  int set_num = block_header.scan_id % RELTMaxSetNumber;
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

  InnoBlockAngles *b1, *b2;

  b1 = &hv_table_[facet_num][h_idx][set_num][0];
  // Perform interpolation for each receiver
  for (uint32_t r = 0; r < RELTChannelNumber; r++, b1++) {
    b2 = b1 + RELTMaxSetNumber * RELTChannelNumber;

    int32_t v;
    v = b1->h_angle * h_offset2 + b2->h_angle * h_offset;
    angles[r].h_angle = v >> kEncoderTableShift;

    v = b1->v_angle * h_offset2 + b2->v_angle * h_offset;
    angles[r].v_angle = v >> kEncoderTableShift;

    if (block_header.scan_id >= RELTMaxSetNumber) {
      angles[r].v_angle = angles[r].v_angle + 18;  //   0.2 / 2 * kInnoAngleUnitPerDegree
    }
  }
}

template <typename T_PointCloud>
void RELTParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
  size_t expected_size = sizeof(RELTDataPacket) + sizeof(InnoAngleHVTableHeader) + sizeof(hv_table_) + 512;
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

  using RELiteAnglehvTable =
      InnoBlockAngles(&)[kPolygonMaxFacets][kPolygonTableSize][RELTMaxSetNumber][kMaxReceiverInSet];
  RELiteAnglehvTable temp_table = reinterpret_cast<RELiteAnglehvTable>(
      *const_cast<uint8_t *>(table + sizeof(RELTDataPacket) + sizeof(InnoAngleHVTableHeader)));

  for (int i = 0; i < kPolygonMaxFacets; i++) {
    for (int j = 0; j < kPolygonTableSize; j++) {
      for (int k = 0; k < RELTMaxSetNumber; k++) {
        for (int l = 0; l < kMaxReceiverInSet; l++) {
          hv_table_[i][j][k][l] = temp_table[i][j][k][l];
        }
      }
    }
  }
}

template <typename T_PointCloud>
void RELTParser<T_PointCloud>::initCorrections() {
  double k_max[3] = {-200, -200, -200};
  double k_min[3] = {200, 200, 200};

  memset(nps_adjustment_, 0, sizeof(nps_adjustment_));
  for (uint32_t scan_id = 0; scan_id < RELTScanlines; scan_id++) {
    for (uint32_t h = 0; h < kHRobinTableEffeHalfSize * 2 + 1; h++) {
      for (uint32_t xyz = 0; xyz < kXYZSize; xyz++) {
        double k = robinElite_kInnoPs2Nps[xyz][scan_id][h];
        double u = k;  // * 0.001 / kAdjustmentUnitInMeterRobin_;
        double q = std::floor(u + 0.5);
        nps_adjustment_[scan_id][h][xyz] = static_cast<int8_t>(q);
        k_max[xyz] = std::max(k_max[xyz], k);
        k_min[xyz] = std::min(k_min[xyz], k);
      }
    }
  }
}

}  // namespace seyond
