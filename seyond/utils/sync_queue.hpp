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

namespace seyond {
template <typename T>
class SyncQueue {
 public:
  SyncQueue() = default;
  ~SyncQueue() {
    is_done_ = true;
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
