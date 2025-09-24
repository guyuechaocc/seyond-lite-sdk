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
#include <seyond/source/source.hpp>
#include <seyond/source/raw_source.hpp>

#ifdef _WIN32
#include <seyond/source/socket_win_source.hpp>
#else
#include <seyond/source/socket_unix_source.hpp>
#endif

#ifdef ENABLE_PCAP_SOURCE
#include <seyond/source/pcap_source.hpp>
#include <seyond/source/pcap_online_source.hpp>
#else
#include <seyond/source/pcap_native_source.hpp>
#endif

namespace seyond {
class SourceFactory {
 public:
  static std::shared_ptr<Source> createSource(SourceType source_type,
                                              const SourceParam& param) {
    std::shared_ptr<Source> source_ptr;
    switch (source_type) {
      case ONLINE:
        source_ptr = std::make_shared<SocketSource>(param);
        break;
      case PCAP_FILE:
        source_ptr = std::make_shared<PcapSource>(param);
        break;
#ifdef ENABLE_PCAP_SOURCE
      case PCAP_ONLINE:
        source_ptr = std::make_shared<PcapOnlineSource>(param);
        break;
#endif
      case RAW_FILE:
        source_ptr = std::make_shared<RawSource>(param);
        break;
      default:
        SY_LOG_ERROR("Unknown source type: %d", static_cast<int>(source_type));
        break;
    }
    return source_ptr;
  }
};
}  // namespace seyond
