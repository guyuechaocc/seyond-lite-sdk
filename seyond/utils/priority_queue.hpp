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
#include <memory>
#include <vector>

#include <seyond/utils/buffer.hpp>

namespace seyond {

struct PacketBuffer {
  uint64_t idx;
  uint16_t sub_idx;
  bool is_last_sub_frame;
  std::shared_ptr<Buffer> pkt;
};


class PriorityQueue {
  struct PacketBufComparator {
    bool operator()(const PacketBuffer& a, const PacketBuffer& b) const {
      if (a.idx != b.idx) {
        return a.idx > b.idx;  // idx small in front
      } else {
        return a.sub_idx > b.sub_idx;  // sub_idx small in front
      }
    }
  };

 public:
  explicit PriorityQueue(size_t q_len = 10) {
    max_q_len_ = q_len;
  }
  ~PriorityQueue() {
  }
  PriorityQueue(const PriorityQueue &rhs) = delete;
  PriorityQueue &operator=(const PriorityQueue &rhs) = delete;

 public:
  inline void push(PacketBuffer job) {
    pq_.emplace(job);
  }

  inline void pop() {
    pq_.pop();
  }

  inline PacketBuffer top() {
    return pq_.top();
  }

  inline bool empty() {
    return pq_.empty();
  }

  inline bool full() {
    return pq_.size() >= max_q_len_;
  }

  inline void clear() {
    while (!pq_.empty()) {
      pq_.pop();
    }
  }

  inline size_t size() {
    return pq_.size();
  }

 private:
  std::priority_queue<PacketBuffer, std::vector<PacketBuffer>, PacketBufComparator> pq_;
  size_t max_q_len_ = 0;
};
}  // namespace seyond
