/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

#pragma once

#include <string>
#include <vector>

namespace seyond {

struct LidarPointXYZIT {
  float x;
  float y;
  float z;
  uint16_t intensity;
  double timestamp;
};

struct LidarPointXYZIRT {
  float x;
  float y;
  float z;
  uint16_t intensity;
  uint16_t ring;
  double timestamp;
};

struct LidarPoint {
  float x;
  float y;
  float z;
  float h_angle;
  float v_angle;
  float radius;
  uint16_t intensity;
  uint16_t scan_id;
  uint16_t scan_idx;
  uint16_t facet;
  uint8_t channel;
  uint8_t in_roi;
  uint8_t elongation;
  uint8_t is_2nd_return;
  uint16_t multi_return;
  uint16_t confidence_level;
  double timestamp;
};

template <typename T_Point>
class LidarPointCloud {
 public:
  typedef T_Point PointT;
  uint32_t index = 0;
  double timestamp = 0.0;
  uint32_t points_num = 0;
  std::vector<T_Point> points;
};

}  // namespace seyond
