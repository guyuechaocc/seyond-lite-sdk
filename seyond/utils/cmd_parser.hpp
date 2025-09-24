/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

#pragma once

#include <string>

namespace seyond {
class CmdParser {
 public:
  CmdParser(int argc, char **argv) : argc_(argc), argv_(argv) {
  }
  ~CmdParser() = default;

  bool hasOption(const std::string &option) const {
    for (int i = 1; i < argc_; ++i) {
      if (argv_[i] == option) {
        return true;
      }
    }
    return false;
  }

  bool hasOption(const std::string &long_option, const std::string &short_option) const {
    for (int i = 1; i < argc_; ++i) {
      if (argv_[i] == long_option || argv_[i] == short_option) {
        return true;
      }
    }
    return false;
  }

  bool getOptionValue(const std::string &option, std::string &value) const {
    for (int i = 1; i < argc_; ++i) {
      if (argv_[i] == option && i + 1 < argc_) {
        value = argv_[i + 1];
        return true;
      }
    }
    return false;
  }

  bool getOptionValue(const std::string &long_option, const std::string &short_option, std::string &value) const {
    for (int i = 1; i < argc_; ++i) {
      if (argv_[i] == long_option || argv_[i] == short_option) {
        if (i + 1 < argc_) {
          value = argv_[i + 1];
          return true;
        }
      }
    }
    return false;
  }

 private:
  int argc_;
  char **argv_;
};
}  // namespace seyond
