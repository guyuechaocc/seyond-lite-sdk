/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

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
#include <seyond/parser/parser_RELT.hpp>
#include <seyond/parser/parser_RE2X.hpp>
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
      case ROBIN_E_LITE:
        source_ptr = std::make_shared<RELTParser<T_PointCloud>>(param);
        break;
      case ROBIN_E2X:
        source_ptr = std::make_shared<RE2XParser<T_PointCloud>>(param);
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
