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

#include <seyond/common/driver_param.hpp>
#include <seyond/common/common_header.hpp>
#include <seyond/utils/buffer.hpp>
#include <seyond/log/log.hpp>
#include <seyond/utils/crc.hpp>

namespace seyond {
class Source {
 public:
  explicit Source(const SourceParam& param);

  void regCallback(const std::function<std::shared_ptr<Buffer>(size_t)>& cb_get_pkt,
                          const std::function<void(std::shared_ptr<Buffer>, bool)>& cb_put_pkt);

  virtual bool init() = 0;
  virtual bool start() = 0;
  virtual void stop();
  virtual void getItemType(uint32_t& item_type) = 0;
  virtual ~Source() {
  }

  // for file source, drag progress bar to seek to a specific frame index, for online source, it will do nothing
  // use enable_progress_drag in SourceParam to enable this feature, default is false
  virtual uint64_t getFrameCount();
  virtual void seekByIndex(uint64_t index);

 protected:
  void pushPacket(std::shared_ptr<Buffer> pkt, bool prefer = true);

  SourceParam source_param_;
  std::function<std::shared_ptr<Buffer>(size_t size)> cb_get_pkt_;
  std::function<void(std::shared_ptr<Buffer>, bool)> cb_put_pkt_;
  std::thread recv_thread_;
  std::atomic<bool> to_exit_recv_;
  bool init_flag_;
  bool start_flag_;
};

inline Source::Source(const SourceParam& param)
    : source_param_(param),
      to_exit_recv_(false),
      init_flag_(false),
      start_flag_(false) {
}

inline void Source::regCallback(const std::function<std::shared_ptr<Buffer>(size_t)>& cb_get_pkt,
                          const std::function<void(std::shared_ptr<Buffer>, bool)>& cb_put_pkt) {
  cb_get_pkt_ = cb_get_pkt;
  cb_put_pkt_ = cb_put_pkt;
}

inline void Source::stop() {
  if (start_flag_) {
    to_exit_recv_ = true;

    if (recv_thread_.joinable()) {
      recv_thread_.join();
    }

    start_flag_ = false;
  }
}

inline void Source::pushPacket(std::shared_ptr<Buffer> pkt, bool prefer) {
  cb_put_pkt_(pkt, prefer);
}

inline uint64_t Source::getFrameCount() {
  return 0;
}

inline void Source::seekByIndex(uint64_t index) {
  SY_LOG_INFO("Source does not support seekByIndex, index: %llu", index);
}

}  // namespace seyond
