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

 protected:
  void pushPacket(std::shared_ptr<Buffer> pkt, bool prefer = true);

  SourceParam source_param_;
  std::function<std::shared_ptr<Buffer>(size_t size)> cb_get_pkt_;
  std::function<void(std::shared_ptr<Buffer>, bool)> cb_put_pkt_;
  std::thread recv_thread_;
  bool to_exit_recv_;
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

}  // namespace seyond
