/*
 *  Copyright (C) 2024 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

#pragma once

#include <iostream>
#include <functional>
#include <cstdarg>
#include <cstring>
#include <chrono>

#ifdef _MSC_VER
#define __FUNCTION_NAME__ __FUNCSIG__
#define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
#else
#define __FUNCTION_NAME__ __PRETTY_FUNCTION__
#define __FILENAME__ (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)
#endif


#define SY_LOG_CRITICAL(...) seyond::Logger::getInstance().logPrint(seyond::LOG_LEVEL_CRITICAL, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)
#define SY_LOG_ERROR(...) seyond::Logger::getInstance().logPrint(seyond::LOG_LEVEL_ERROR, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)
#define SY_LOG_WARN(...) seyond::Logger::getInstance().logPrint(seyond::LOG_LEVEL_WARN, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)
#define SY_LOG_INFO(...) seyond::Logger::getInstance().logPrint(seyond::LOG_LEVEL_INFO, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)
#define SY_LOG_DEBUG(...) seyond::Logger::getInstance().logPrint(seyond::LOG_LEVEL_DEBUG, __FILENAME__, __LINE__, __FUNCTION_NAME__, __VA_ARGS__)

namespace seyond {

enum LogLevel {
  LOG_LEVEL_CRITICAL = 0,
  LOG_LEVEL_ERROR,
  LOG_LEVEL_WARN,
  LOG_LEVEL_INFO,
  LOG_LEVEL_DEBUG
};

static const char *getLogLevelName(enum LogLevel severity) {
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

static const char *getLogLevelColor(enum LogLevel severity) {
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

static const char *getTimestampNow() {
  static char buf[32];
  uint64_t now =
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch())
          .count();
  std::time_t time_t_now = now / 1000000;
  // auto gmtime = std::gmtime(&time_t_now);
  auto local_time = std::localtime(&time_t_now);
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %T.", local_time);
  std::snprintf(buf + std::strlen(buf), sizeof(buf) - std::strlen(buf), "%06lu", now % 1000000);
  return buf;
}

static void defaultLogCallback(enum LogLevel level, const char *file, int line, const char *function, const char *msg) {
  if (level > LOG_LEVEL_INFO) {
    std::cerr << getTimestampNow() << " [" << getLogLevelColor(level) << getLogLevelName(level) << "\033[0m] <"
              << file << ":" << line << ">: " << msg << std::endl;
  } else {
    std::cout << getTimestampNow() << " [" << getLogLevelColor(level) << getLogLevelName(level) << "\033[0m] <"
              << file << ":" << line << ">: " << msg << std::endl;
  }
}

static void miniLogCallback(enum LogLevel level, const char *file, int line, const char *function, const char *msg) {
  if (level > LOG_LEVEL_INFO) {
    std::cerr << getLogLevelColor(level) << msg << "\033[0m " << std::endl;
  } else {
    std::cout << getLogLevelColor(level) << msg << "\033[0m " << std::endl;
  }
}

class Logger {
 public:
  static Logger &getInstance() {
    static Logger instance;
    return instance;
  }

  void setLogLevel(int level) {
    log_level_ = level;
  }

  void setLogCallback(std::function<void(enum LogLevel, const char *, int, const char *, const char *)> callback) {
    log_callback_ = callback;
  }

  void setDefaultLogCallback(bool mini = false) {
    if (mini) {
      setLogCallback(miniLogCallback);
    } else {
      setLogCallback(defaultLogCallback);
    }
  }

  void logPrint(enum LogLevel level, const char *file, int line, const char *func, const char *format, ...) {
    if (level > log_level_) {
      return;
    }

    char msg[1024] = {0};
    va_list args;
    va_start(args, format);
    vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);

    if (log_callback_ != nullptr) {
      log_callback_(level, file, line, func, msg);
    }
  }

 private:
  Logger() : log_level_(LOG_LEVEL_INFO) {
  }
  ~Logger() = default;

  Logger(const Logger &) = delete;
  Logger &operator=(const Logger &) = delete;

 private:
  int log_level_;
  std::function<void(enum LogLevel, const char *, int, const char *, const char *)> log_callback_ = nullptr;
};

}  // namespace seyond
