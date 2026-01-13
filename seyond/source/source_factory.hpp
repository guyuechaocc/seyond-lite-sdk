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
      case ONLINE_NO_HTTP:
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
