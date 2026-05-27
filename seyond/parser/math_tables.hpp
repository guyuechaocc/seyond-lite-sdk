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

#include <cmath>

#include <seyond/common/common_header.hpp>

namespace seyond {

/**
 * @brief MathTables
 */
class MathTables {
 private:
  static const int32_t kDegreeInPi = 180;
  static const int32_t kAngleTableSize = 2 * kInnoAngleUnitPerPiRad;

 private:
  double sin_table_[kAngleTableSize + 1];
  double cos_table_[kAngleTableSize + 1];

  MathTables() {
    for (int32_t i = 0; i <= kAngleTableSize; ++i) {
      double angle = i * kRadPerInnoAngleUnit;
      cos_table_[i] = std::cos(angle);
      sin_table_[i] = std::sin(angle);
    }
  }

  MathTables(const MathTables&) = delete;
  MathTables& operator=(const MathTables&) = delete;

 public:
  static const MathTables& instance() {
    static const MathTables tables;
    return tables;
  }


  /**
   * @brief Convert degree to radian
   * @param v Degree to be converted
   * @return Return the radian
   */
  inline static double degree_to_rad(double v) {
    return v * M_PI / kDegreeInPi;
  }

   /**
   * @brief Convert degree to innoAangle
   * @param v Degree to be converted
   * @return Return the innoAangle
   */
  inline static double degree_to_innoAngle(double v) {
    return v * kInnoAngleUnitPerDegree;
  }

  /**
   * @brief Convert degree to inno angle unit.
   *        The inno angle unit is defined as kInnoAngleUnitPerPiRad per pi radian.
   *        The inno angle unit is defined as kInnoAngleUnitPerDegree per degree.
   * @param theta Degree to be converted
   * @return Return the inno angle unit
   */
  inline static double get_scaled_theta(double theta) {
    if (theta < 0) {
      int32_t multiple = 1 + (static_cast<int>(theta) / -360);
      theta += 360 * multiple;
    }
    if (theta >= 360) {
      int32_t multiple = static_cast<int32_t>(theta) / 360;
      theta -= 360 * multiple;
    }
    return theta * kInnoAngleUnitPerDegree;
  }


  /**
   * @brief lookup sin table in inno angle unit.
   * @param i Inno angle unit
   * @return Return the sin value
   */
  inline double sin(int i) const {
    return sin_table_[i];
  }

  /**
   * @brief lookup cos table in inno angle unit.
   * @param i Inno angle unit
   * @return Return the cos value
   */
  inline double cos(int i) const {
    return cos_table_[i];
  }
};

}  // namespace seyond
