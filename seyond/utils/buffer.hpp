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

#include <cstddef>
#include <cstdint>
#include <vector>

namespace seyond {

enum ProducerStatus {
  PRODUCER_STATUS_NORMAL = 0,
  PRODUCER_STATUS_EXIT,
  PRODUCER_STATUS_FILE_REPEAT
};

class Buffer {
 public:
  explicit Buffer(size_t buf_size) : data_size_(0) {
    buf_.resize(buf_size);
    buf_size_ = buf_size;
    status_code_ = PRODUCER_STATUS_NORMAL;
  }

  ~Buffer() = default;

  uint8_t* buf() {
    return buf_.data();
  }

  size_t bufSize() const {
    return buf_size_;
  }

  uint8_t* data() {
    return buf();
  }

  void resize(size_t size) {
    if (size == buf_size_) {
      return;
    } else if (size > buf_size_) {
      buf_.resize(size);
      buf_size_ = size;
    } else {
      buf_.resize(size);
      buf_.shrink_to_fit();
      buf_size_ = size;
    }
  }

  size_t dataSize() const {
    return data_size_;
  }

  void setData(size_t data_size) {
    data_size_ = data_size;
  }

  ProducerStatus statusCode() const {
    return status_code_;
  }

  void setStatusCode(ProducerStatus status_code) {
    status_code_ = status_code;
  }

 private:
  std::vector<uint8_t> buf_;
  size_t buf_size_;
  size_t data_size_;
  ProducerStatus status_code_;
};
}  // namespace seyond
