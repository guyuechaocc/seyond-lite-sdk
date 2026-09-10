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

#include <iostream>
#include <functional>
#include <cstdarg>
#include <cstring>
#include <cinttypes>
#include <chrono>
#include <memory>
#include <atomic>
#include <utility>
#include <string>
#include <seyond/utils/sync_queue.hpp>
#include <fstream>
#include <thread>

#ifdef _MSC_VER
#define __FUNCTION_NAME__ __FUNCSIG__
#define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
#else
#define __FUNCTION_NAME__ __PRETTY_FUNCTION__
#define __FILENAME__ (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)
#endif

#define SY_LOG(level, ...) \
  seyond::Logger::getInstance().logPrint(level, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)

#define SY_LOG_CRITICAL(...) SY_LOG(seyond::LOG_LEVEL_CRITICAL, __VA_ARGS__)
#define SY_LOG_ERROR(...)    SY_LOG(seyond::LOG_LEVEL_ERROR,    __VA_ARGS__)
#define SY_LOG_WARN(...)     SY_LOG(seyond::LOG_LEVEL_WARN,     __VA_ARGS__)
#define SY_LOG_INFO(...)     SY_LOG(seyond::LOG_LEVEL_INFO,     __VA_ARGS__)
#define SY_LOG_DEBUG(...)    SY_LOG(seyond::LOG_LEVEL_DEBUG,    __VA_ARGS__)

namespace seyond {

enum LogLevel {
  LOG_LEVEL_CRITICAL = 0,
  LOG_LEVEL_ERROR,
  LOG_LEVEL_WARN,
  LOG_LEVEL_INFO,
  LOG_LEVEL_DEBUG
};

inline const char *getLogLevelName(enum LogLevel severity) {
  switch (severity) {
    case LOG_LEVEL_CRITICAL:
      return "CRIT";
    case LOG_LEVEL_ERROR:
      return "ERRO";
    case LOG_LEVEL_WARN:
      return "WARN";
    case LOG_LEVEL_INFO:
      return "INFO";
    case LOG_LEVEL_DEBUG:
      return "DEBG";
    default:
      return "UNKN";
  }
}

inline const char *getLogLevelColor(enum LogLevel severity) {
  switch (severity) {
    case LOG_LEVEL_CRITICAL:
      return "\033[31m";  // Red
    case LOG_LEVEL_ERROR:
      return "\033[31m";  // Red
    case LOG_LEVEL_WARN:
      return "\033[33m";  // Yellow
    case LOG_LEVEL_INFO:
      return "\033[32m";  // Green
    case LOG_LEVEL_DEBUG:
      return "\033[36m";  // Cyan
    default:
      return "\033[31m";
  }
}

inline uint64_t getThreadId() {
  return std::hash<std::thread::id>{}(std::this_thread::get_id());
}

inline const char *getTimestampNow() {
  thread_local char buf[32];
  uint64_t now =
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch())
          .count();
  std::time_t time_t_now = now / 1000000;
  std::tm local_time;

#ifdef _WIN32
  // MSVC
  localtime_s(&local_time, &time_t_now);
#else
  // POSIX
  localtime_r(&time_t_now, &local_time);
#endif
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S.", &local_time);
  std::snprintf(buf + std::strlen(buf), sizeof(buf) - std::strlen(buf), "%06" PRIu64, now % 1000000);
  return buf;
}

inline void defaultLogCallback(enum LogLevel level, const char *file, int line, const char *function, const char *msg) {
  char line_buf[2048];
  std::snprintf(line_buf, sizeof(line_buf),
    "%s [%s%s\033[0m] [%04" PRIu64 "] <%s:%d>: %s\n",
    getTimestampNow(), getLogLevelColor(level), getLogLevelName(level),
    getThreadId() & 0xFFFF, file, line, msg);
  if (level < LOG_LEVEL_INFO) {
    std::cerr << line_buf;
  } else {
    std::cout << line_buf;
  }
}

inline void miniLogCallback(enum LogLevel level, const char *file, int line, const char *function, const char *msg) {
  char line_buf[2048];
  std::snprintf(line_buf, sizeof(line_buf),
    "%s%s\033[0m\n",
    getLogLevelColor(level), msg);
  if (level < LOG_LEVEL_INFO) {
    std::cerr << line_buf;
  } else {
    std::cout << line_buf;
  }
}

class Logger {
 public:
  static Logger &getInstance() {
    static Logger instance;
    return instance;
  }

  void setLogLevel(int level) {
    log_level_.store(level, std::memory_order_relaxed);
  }

  void getLogLevel(LogLevel &level) {
    level = static_cast<LogLevel>(log_level_.load(std::memory_order_relaxed));
  }

  using seyondLogCallback = std::function<void(enum LogLevel, const char *, int, const char *, const char *)>;
  using seyondLogCallbackPtr = std::shared_ptr<seyondLogCallback>;

  void setLogCallback(seyondLogCallback callback) {
    auto new_cb = std::make_shared<seyondLogCallback>(std::move(callback));
    std::atomic_store(&log_callback_, new_cb);
  }

  void setDefaultLogCallback(bool mini = false) {
    if (mini) {
      setLogCallback(miniLogCallback);
    } else {
      setLogCallback(defaultLogCallback);
    }
  }

  void setLogFile(const std::string& filepath) {
    if (!file_writer_) {
      file_writer_ = std::make_shared<FileWriter>();
    }
    file_writer_->start(filepath);
  }

  void stopLogFile() {
    if (file_writer_) {
      file_writer_->stop();
      file_writer_.reset();
    }
  }

  void flushLogFile() {
    if (file_writer_) {
      file_writer_->flush();
    }
  }

  void logPrint(enum LogLevel level, const char *file, int line, const char *func, const char *format, ...) {
    if (level > log_level_.load(std::memory_order_relaxed)) {
      return;
    }

    char msg[1024] = {0};
    va_list args;
    va_start(args, format);
    int needed = vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);

    if (needed >= static_cast<int>(sizeof(msg))) {
      static const char trunc_tag[] = "...<trunc>";
      char *dst = msg + sizeof(msg) - sizeof(trunc_tag);
      std::memcpy(dst, trunc_tag, sizeof(trunc_tag));
    }

    auto cb = std::atomic_load(&log_callback_);
    if (cb && *cb) {
      (*cb)(level, file, line, func, msg);
    }

    if (file_writer_) {
      char line_buf[2048];
      std::snprintf(line_buf, sizeof(line_buf),
        "%s [%s] [%04" PRIu64 "] <%s:%d>: %s",
        getTimestampNow(), getLogLevelName(level), getThreadId() & 0xFFFF, file, line, msg);
      file_writer_->push(std::string(line_buf));
    }
  }

 private:
  class FileWriter {
   public:
    FileWriter() : is_running_(false) {}
    ~FileWriter() { stop(); }

    void start(const std::string& filepath) {
      std::lock_guard<std::mutex> lg(mtx_);
      if (is_running_) return;

      file_.open(filepath, std::ios::app | std::ios::binary);
      if (!file_.is_open()) {
        return;
      }

      is_running_ = true;
      writer_thread_ = std::thread([this] { this->writeLoop(); });
    }

    void stop() {
      {
        std::lock_guard<std::mutex> lg(mtx_);
        if (!is_running_) return;
        is_running_ = false;
        log_queue_.push("");  // Push an empty string to wake up the writer thread if it's waiting
      }
      if (writer_thread_.joinable()) {
        writer_thread_.join();
      }
      if (file_.is_open()) {
        file_.flush();
        file_.close();
      }
    }

    void flush() {
      std::lock_guard<std::mutex> lg(file_mtx_);
      if (file_.is_open()) {
        file_.flush();
      }
    }

    void push(const std::string& log_line) {
      log_queue_.push(log_line);
    }

   private:
    void writeLoop() {
      std::string line;
      while (true) {
        line = log_queue_.popWait();
        if (!is_running_ && log_queue_.size() == 0) break;
        if (!line.empty()) {
          std::lock_guard<std::mutex> lg(file_mtx_);
          file_ << line << "\n";
          file_.flush();  // if you want to flush after every line, otherwise you can remove this line for better performance
        }
      }
      while (log_queue_.size() > 0) {
        line = log_queue_.pop();
        if (!line.empty()) {
          std::lock_guard<std::mutex> lg(file_mtx_);
          file_ << line << "\n";
        }
      }
      std::lock_guard<std::mutex> lg(file_mtx_);
      file_.flush();
    }

   private:
    bool is_running_;
    std::mutex mtx_;  // just for is_running_ flag
    std::mutex file_mtx_;
    std::thread writer_thread_;
    std::ofstream file_;
    seyond::SyncQueue<std::string> log_queue_;
  };

  Logger() : log_level_(LOG_LEVEL_INFO) {
  }
  ~Logger() {
    stopLogFile();
  }

  Logger(const Logger &) = delete;
  Logger &operator=(const Logger &) = delete;

 private:
  std::atomic<int> log_level_;
  seyondLogCallbackPtr log_callback_;
  std::shared_ptr<FileWriter> file_writer_;
};

}  // namespace seyond
