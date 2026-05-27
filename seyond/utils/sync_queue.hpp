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

#include <condition_variable>
#include <mutex>
#include <queue>
#include <utility>

namespace seyond {
template <typename T>
class SyncQueue {
 public:
  SyncQueue() = default;
  ~SyncQueue() {
    {
      std::lock_guard<std::mutex> lg(mtx_);
      is_done_ = true;
    }
    cv_.notify_all();
  }
  inline size_t push(const T& msg) {
    bool is_empty = false;
    size_t size = 0;

    {
      std::lock_guard<std::mutex> lg(mtx_);
      is_empty = queue_.empty();
      queue_.push(msg);
      size = queue_.size();
    }

    if (is_empty) {
      cv_.notify_one();
    }

    return size;
  }

  inline T popWait() {
    T msg;

    std::unique_lock<std::mutex> ul(mtx_);
    cv_.wait_for(ul, std::chrono::milliseconds(150), [this] { return (!queue_.empty() || is_done_); });
    if (!queue_.empty()) {
      msg = queue_.front();
      queue_.pop();
    }

    return msg;
  }

  inline T pop() {
    T msg;

    std::lock_guard<std::mutex> lg(mtx_);
    if (!queue_.empty()) {
      msg = queue_.front();
      queue_.pop();
    }

    return msg;
  }

  inline size_t size() {
    std::lock_guard<std::mutex> lg(mtx_);
    return queue_.size();
  }

  inline void clear() {
    std::queue<T> empty_queue;
    std::lock_guard<std::mutex> lg(mtx_);
    swap(empty_queue, queue_);
  }

 private:
  bool is_done_ = false;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::queue<T> queue_;
};
}  // namespace seyond
