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
#include <fstream>
#include <memory>
#include <chrono>

#include <seyond/source/source.hpp>

namespace seyond {
class RawSource : public Source {
 public:
  explicit RawSource(const SourceParam& param);
  ~RawSource() override;

  bool init() override;
  bool start() override;
  void getItemType(uint32_t& item_type) override;

 private:
  void splitRawFile(bool check_type = false);

  bool is_first_pkt_;
  std::ifstream raw_file_;
  double elapsed_time_{0.0};
  uint32_t item_type_{INNO_ITEM_TYPE_NONE};
};

inline RawSource::RawSource(const SourceParam& param) : Source(param), is_first_pkt_(true) {
}

inline RawSource::~RawSource() {
  stop();
}

inline bool RawSource::init() {
  if (init_flag_) {
    return true;
  }

  raw_file_.open(source_param_.raw_file, std::ios::binary);
  if (!raw_file_.is_open()) {
    SY_LOG_ERROR("Failed to open raw file: %s", source_param_.raw_file.c_str());
    return false;
  }

  init_flag_ = true;
  return true;
}

inline bool RawSource::start() {
  if (start_flag_) {
    return true;
  }

  if (!init_flag_) {
    SY_LOG_ERROR("Raw source not initialized");
    return false;
  }

  to_exit_recv_ = false;
  recv_thread_ = std::thread(&RawSource::splitRawFile, this, false);
  start_flag_ = true;
  return true;
}

inline void RawSource::getItemType(uint32_t& item_type) {
  item_type = item_type_;
  if (start_flag_) {
    SY_LOG_ERROR("Raw source is running, please stop it before getting item type");
    return;
  }
  bool cur_init_flag = init_flag_;
  if (!init()) {
    SY_LOG_ERROR("Failed to initialize raw source");
    return;
  }
  splitRawFile(true);
  raw_file_.clear();
  raw_file_.close();
  init_flag_ = false;  // reset init flag
  if (cur_init_flag) {
    init();  // it has successfully initialized once, will init fail?
  }

  item_type = item_type_;
}

inline void RawSource::splitRawFile(bool check_type) {
  size_t kMaxReadSize = 65536;
  while (!to_exit_recv_) {
    std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
    bool is_prefer = false;
    bool is_status_pkt = false;
    raw_file_.read(reinterpret_cast<char*>(pkt->buf()), sizeof(InnoCommonHeader));
    InnoCommonHeader *header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
    if (header->size > kMaxReadSize) {
      // may be a table packet
      pkt->resize(header->size);
      header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
    }

    if (raw_file_.eof()) {
      if (check_type) {
        // if cannot find a valid packet, break
        break;
      }
      if (source_param_.file_loop) {
        raw_file_.clear();
        raw_file_.seekg(0, std::ios::beg);
        is_first_pkt_ = true;
        pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_FILE_REPEAT);
        SY_LOG_INFO("Raw file loop: %s", source_param_.raw_file.c_str());
        pushPacket(pkt, false);
        continue;
      } else {
        SY_LOG_INFO("Reached end of raw file: %s", source_param_.raw_file.c_str());
        to_exit_recv_ = true;
        pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_EXIT);
        pushPacket(pkt, false);
        break;
      }
    }

    if (raw_file_.fail()) {
      SY_LOG_ERROR("Failed to read raw file: %s", source_param_.raw_file.c_str());
      to_exit_recv_ = true;
      pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_EXIT);
      pushPacket(pkt, false);
      break;
    }


    size_t need_read_size = header->size - sizeof(InnoCommonHeader);
    raw_file_.read(reinterpret_cast<char*>(pkt->buf() + sizeof(InnoCommonHeader)), need_read_size);
    is_status_pkt = false;
    if (header->version.magic_number != kInnoMagicNumberDataPacket &&
        header->version.magic_number != kInnoMagicNumberStatusPacket) {
      SY_LOG_ERROR("Magic number error: %u", header->version.magic_number);
#ifdef ENABLE_CRC_CHECK
    } else if (!CRC::crc32c_check_header(header)) {
      SY_LOG_ERROR("CRC check failed");
#endif
    } else {
      pkt->setData(header->size);
      is_prefer = true;
    }
    if (header->version.magic_number == kInnoMagicNumberStatusPacket) {
      is_status_pkt = true;
    }

    if (check_type && is_prefer) {
      is_prefer = false;
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (header->version.magic_number == kInnoMagicNumberDataPacket && !isMessageItem(data_pkt_header->type) &&
          !isTableItem(data_pkt_header->type)) {
        item_type_ = data_pkt_header->type;
        pushPacket(pkt, false);
        break;
      }
    }

    if (is_prefer && !is_status_pkt && source_param_.speed_control) {
      if (is_first_pkt_) {
        auto start_time = std::chrono::system_clock::now();
        double pkt_start_time = header->ts_start_us / 1e6;

        // elapsed_time_ = start_time - pkt_start_time;
        elapsed_time_ = std::chrono::duration<double>(start_time.time_since_epoch()).count() - pkt_start_time;

        if (pkt_start_time > 0) {
          is_first_pkt_ = false;
        }
      } else {
        auto now = std::chrono::system_clock::now();
        double cur_pkt_time = header->ts_start_us / 1e6;

        // cur_pkt_time - pkt_start_time = cur_time - start_time + need_sleep_time
        // => need_sleep_time = cur_pkt_time - cur_time + start_time - pkt_start_time
        // => need_sleep_time = elapsed_time_ + cur_pkt_time - cur_time

        double need_sleep_time =
            elapsed_time_ + cur_pkt_time - std::chrono::duration<double>(now.time_since_epoch()).count();
        if (need_sleep_time > 0) {
          std::this_thread::sleep_for(std::chrono::duration<double>(need_sleep_time));
        }
      }
    }

    pushPacket(pkt, is_prefer);
  }
}

}  // namespace seyond
