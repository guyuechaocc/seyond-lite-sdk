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
