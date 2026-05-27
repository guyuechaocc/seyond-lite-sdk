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
  uint32_t pointsNum() const {
    return static_cast<uint32_t>(points.size());
  }

  typedef T_Point PointT;
  uint32_t index = 0;             // frame index, start from 0
  double timestamp = 0.0;         // timestamp of the frame start time, in seconds, precision up to microseconds

  bool is_complete = false;       // whether the frame is complete or has packet loss
  uint16_t lossed_packets = 0;    // The number of lost packets before the last received packet
  uint16_t expected_packets = 0;  // The number of expected packets before the last received packet

  std::vector<T_Point> points;
};

}  // namespace seyond
