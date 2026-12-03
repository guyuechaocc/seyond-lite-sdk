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

#include <vector>
#include <thread>
#include <functional>
#include <memory>

#include <seyond/log/log.hpp>
#include <seyond/common/driver_param.hpp>
#include <seyond/parser/parser.hpp>
#include <seyond/parser/parser_FK.hpp>
#include <seyond/parser/parser_RWG.hpp>
#include <seyond/parser/parser_RW14.hpp>
#include <seyond/parser/parser_RELT.hpp>
#include <seyond/parser/parser_RE2X.hpp>
#include <seyond/parser/parser_RE2.hpp>
#include <seyond/parser/parser_HB.hpp>

namespace seyond {

template <typename T_PointCloud>
class ParserFactory {
 public:
  static std::shared_ptr<Parser<T_PointCloud>> createParser(LidarType lidar_type, const ParserParam& param) {
    std::shared_ptr<Parser<T_PointCloud>> source_ptr;
    switch (lidar_type) {
      case FALCON_K:
        source_ptr = std::make_shared<FalconKParser<T_PointCloud>>(param);
        break;
      case ROBIN_W_GENERIC:
        source_ptr = std::make_shared<RWGParser<T_PointCloud>>(param);
        break;
      case ROBIN_W_1_4:
        source_ptr = std::make_shared<RW14Parser<T_PointCloud>>(param);
        break;
      case ROBIN_E_LITE:
        source_ptr = std::make_shared<RELTParser<T_PointCloud>>(param);
        break;
      case ROBIN_E2X:
        source_ptr = std::make_shared<RE2XParser<T_PointCloud>>(param);
        break;
      case ROBIN_E2:
        source_ptr = std::make_shared<RE2Parser<T_PointCloud>>(param);
        break;
      case HUMMINGBIRD_D1:
        source_ptr = std::make_shared<HBParser<T_PointCloud>>(param);
        break;
      default:
        SY_LOG_ERROR("Unknown lidar type: %s", lidarTypeToStr(lidar_type).c_str());
        break;
    }
    return source_ptr;
  }
};
}  // namespace seyond
