/**
 *  Copyright (C) 2025 - Seyond Inc.
 *
 *  All Rights Reserved.
 *
 *  $Id$
 */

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

 public:
  MathTables() {
    for (int32_t i = 0; i <= kAngleTableSize; ++i) {
      double angle = i * kRadPerInnoAngleUnit;
      cos_table_[i] = std::cos(angle);
      sin_table_[i] = std::sin(angle);
    }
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
  inline double sin(int i) {
    return sin_table_[i];
  }

  /**
   * @brief lookup cos table in inno angle unit.
   * @param i Inno angle unit
   * @return Return the cos value
   */
  inline double cos(int i) {
    return cos_table_[i];
  }
};

}  // namespace seyond
