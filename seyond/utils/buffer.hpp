/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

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
