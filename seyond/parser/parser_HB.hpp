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
} HBDataPacket;
static_assert(sizeof(HBDataPacket) == 70, "HBDataPacket size mismatch");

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
} HBBlockHeader;
static_assert(sizeof(HBBlockHeader) == 10, "HBBlockHeader size mismatch");

typedef struct {
  uint32_t refl : 12;    /* reflectance or intensity robin 1-4095  */
  uint32_t radius : 18;         /* distance in distance unit, distance unit:1/400m, range [0, 655.35m] */
  uint32_t is_2nd_return: 1;    /* RWG: 1: possible dusy point, 0: normal point*/
  uint32_t firing: 1;           /* 0: weak, 1: strong */
} HBCoChannelPoint;
static_assert(sizeof(HBCoChannelPoint) == 4, "HBCoChannelPoint size mismatch");

typedef struct {
  HBBlockHeader header;
  HBCoChannelPoint points[0];
} HBBlock;
static_assert(sizeof(HBBlock) == 10, "HBBlock size mismatch");

#pragma pack(pop)

static const uint32_t HBChannelNumber = kInnoCompactChannelNumber;

static const int32_t HBFovTopLeftAngle = static_cast<int32_t>(-70.0 * kInnoAngleUnitPerDegree);
static const int32_t HBFovTopRightAngle = static_cast<int32_t>(70.0 * kInnoAngleUnitPerDegree);
static const int32_t HBFovTopLowAngle = static_cast<int32_t>(-47.5 * kInnoAngleUnitPerDegree);
static const int32_t HBFovTopHighAngle = static_cast<int32_t>(47.5 * kInnoAngleUnitPerDegree);






template <typename T_PointCloud>
class HBParser : public Parser<T_PointCloud> {
 public:
  explicit HBParser(const ParserParam& param);
  ~HBParser() = default;
  bool isPreferPacketItem(uint32_t item_type) override;
  void decodeInnoDataPacket(const uint8_t* packet, size_t size) override;
  bool isTablePacketItem(uint32_t item_type, size_t size) override;
  void initTableItem(const uint8_t* table, size_t size) override;

 private:
  void initCorrections();
  void calculateAngles(const HBBlockHeader& block_header);

  InnoBlockAngles hv_table_[192][256];
  InnoBlockAngles angles[HBChannelNumber];
};

template <typename T_PointCloud>
HBParser<T_PointCloud>::HBParser(const ParserParam& param)
    : Parser<T_PointCloud>(param) {
  initCorrections();
  this->setHVTableFromFile();
}

template <typename T_PointCloud>
bool HBParser<T_PointCloud>::isPreferPacketItem(uint32_t item_type) {
  return item_type == INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD;
}

template <typename T_PointCloud>
bool HBParser<T_PointCloud>::isTablePacketItem(uint32_t item_type, size_t size) {
  return item_type == INNO_HB_ITEM_TYPE_ANGLEHV_TABLE;
}

template <typename T_PointCloud>
void HBParser<T_PointCloud>::decodeInnoDataPacket(const uint8_t* packet, size_t size) {
  const HBDataPacket* pkt = reinterpret_cast<const HBDataPacket*>(packet);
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
  const HBBlock *block =
      reinterpret_cast<const HBBlock *>(reinterpret_cast<const char *>(pkt) + sizeof(HBDataPacket));
  for (uint32_t i = 0; i < pkt->item_number;
       i++, block = reinterpret_cast<const HBBlock *>(reinterpret_cast<const char *>(block) + unit_size)) {
    // get angles
    calculateAngles(block->header);
    const double block_ts = block->header.ts_10us / 1e5 + current_ts_start_;
    const uint16_t block_facet = block->header.facet;
    const uint8_t block_in_roi = block->header.in_roi;
    const uint16_t block_scan_id = block->header.scan_id;
    const uint16_t block_scan_idx = block->header.scan_idx;

    for (uint32_t ch = 0; ch < HBChannelNumber; ch++) {
      for (uint32_t m = 0; m < return_number; m++) {
        // inside fov
        // if (angles[ch].h_angle < HBFovTopLeftAngle || angles[ch].h_angle > HBFovTopRightAngle ||
        //     angles[ch].v_angle < HBFovTopLowAngle || angles[ch].v_angle > HBFovTopHighAngle) {
        //   continue;
        // }

        const HBCoChannelPoint &pt = block->points[ch + (m << kInnoCompactChannelNumberBit)];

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
        setRing(point, block_scan_id);
        setScanId(point, block_scan_id);
        setScanIdx(point, block_scan_idx + ch);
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
void HBParser<T_PointCloud>::calculateAngles(const HBBlockHeader &block_header) {
  int scan_id = block_header.scan_id;
  int scan_idx = block_header.scan_idx;

  for (uint32_t r = 0; r < HBChannelNumber; r++) {
    angles[r].h_angle = hv_table_[scan_id][scan_idx + r].h_angle;
    angles[r].v_angle = hv_table_[scan_id][scan_idx + r].v_angle;
  }
}

template <typename T_PointCloud>
void HBParser<T_PointCloud>::initTableItem(const uint8_t* table, size_t size) {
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
}

template <typename T_PointCloud>
void HBParser<T_PointCloud>::initCorrections() {
  // nothing to do
}

}  // namespace seyond
