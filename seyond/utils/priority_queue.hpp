/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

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
    return pq_.size() > max_q_len_;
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
