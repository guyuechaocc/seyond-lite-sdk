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
#include <seyond/common/driver_param.hpp>

namespace seyond {

inline void fix_falcon_imu_orientation(InnoStatusPacket &pkt, bool is_k24 = false) {
  if (static_cast<InnoLidarType>(pkt.common.lidar_type) == INNO_LIDAR_TYPE_FALCON) {
    // 13 degree correction
    float fix_rad = 0.22689280276;
    float cos_value = cos(fix_rad);
    float sin_value = sin(fix_rad);

    float accel_x_unit = 0.0F;
    float accel_y_unit = 0.0F;
    float accel_z_unit = 0.0F;
    float gyro_x_unit = 0.0F;
    float gyro_y_unit = 0.0F;
    float gyro_z_unit = 0.0F;
    float accel_x_ = 0.0F;
    float accel_y_ = 0.0F;
    float accel_z_ = 0.0F;
    float gyro_x_ = 0.0F;
    float gyro_y_ = 0.0F;
    float gyro_z_ = 0.0F;

    // sync to lidar coordinate system
    if (is_k24) {
      // for falcon-k24
      accel_x_unit = pkt.sensor_readings.accel_unit_z;
      accel_y_unit = -pkt.sensor_readings.accel_unit_y;
      accel_z_unit = pkt.sensor_readings.accel_unit_x;
      gyro_x_unit = pkt.sensor_readings.gyro_unit_z;
      gyro_y_unit = -pkt.sensor_readings.gyro_unit_y;
      gyro_z_unit = pkt.sensor_readings.gyro_unit_x;
      accel_x_ = static_cast<int16_t>(pkt.sensor_readings.accel_z);
      accel_y_ = -static_cast<int16_t>(pkt.sensor_readings.accel_y);
      accel_z_ = static_cast<int16_t>(pkt.sensor_readings.accel_x);
      gyro_x_ = static_cast<int16_t>(pkt.sensor_readings.gyro_z);
      gyro_y_ = -static_cast<int16_t>(pkt.sensor_readings.gyro_y);
      gyro_z_ = static_cast<int16_t>(pkt.sensor_readings.gyro_x);
    } else {
      // for falcon-k
      accel_x_unit = pkt.sensor_readings.accel_unit_z;
      accel_y_unit = -pkt.sensor_readings.accel_unit_x;
      accel_z_unit = -pkt.sensor_readings.accel_unit_y;
      gyro_x_unit = pkt.sensor_readings.gyro_unit_z;
      gyro_y_unit = -pkt.sensor_readings.gyro_unit_x;
      gyro_z_unit = -pkt.sensor_readings.gyro_unit_y;
      accel_x_ = static_cast<int16_t>(pkt.sensor_readings.accel_z);
      accel_y_ = -static_cast<int16_t>(pkt.sensor_readings.accel_x);
      accel_z_ = -static_cast<int16_t>(pkt.sensor_readings.accel_y);
      gyro_x_ = static_cast<int16_t>(pkt.sensor_readings.gyro_z);
      gyro_y_ = -static_cast<int16_t>(pkt.sensor_readings.gyro_x);
      gyro_z_ = -static_cast<int16_t>(pkt.sensor_readings.gyro_y);
    }

    // clockwise rotation
    float new_accel_x_unit = accel_x_unit * cos_value - accel_z_unit * sin_value;
    float new_accel_y_unit = accel_y_unit;
    float new_accel_z_unit = accel_x_unit * sin_value + accel_z_unit * cos_value;
    float new_gyro_x_unit = gyro_x_unit * cos_value - gyro_z_unit * sin_value;
    float new_gyro_y_unit = gyro_y_unit;
    float new_gyro_z_unit = gyro_x_unit * sin_value + gyro_z_unit * cos_value;


    pkt.sensor_readings.accel_unit_x = static_cast<int32_t>(new_accel_x_unit);
    pkt.sensor_readings.accel_unit_y = static_cast<int32_t>(new_accel_y_unit);
    pkt.sensor_readings.accel_unit_z = static_cast<int32_t>(new_accel_z_unit);
    pkt.sensor_readings.gyro_unit_x = static_cast<int32_t>(new_gyro_x_unit);
    pkt.sensor_readings.gyro_unit_y = static_cast<int32_t>(new_gyro_y_unit);
    pkt.sensor_readings.gyro_unit_z = static_cast<int32_t>(new_gyro_z_unit);

    float new_accel_x_ = accel_x_ * cos_value - accel_z_ * sin_value;
    float new_accel_y_ = accel_y_;
    float new_accel_z_ = accel_x_ * sin_value + accel_z_ * cos_value;
    float new_gyro_x_ = gyro_x_ * cos_value - gyro_z_ * sin_value;
    float new_gyro_y_ = gyro_y_;
    float new_gyro_z_ = gyro_x_ * sin_value + gyro_z_ * cos_value;

    pkt.sensor_readings.accel_x = static_cast<uint16_t>(new_accel_x_);
    pkt.sensor_readings.accel_y = static_cast<uint16_t>(new_accel_y_);
    pkt.sensor_readings.accel_z = static_cast<uint16_t>(new_accel_z_);
    pkt.sensor_readings.gyro_x = static_cast<uint16_t>(new_gyro_x_);
    pkt.sensor_readings.gyro_y = static_cast<uint16_t>(new_gyro_y_);
    pkt.sensor_readings.gyro_z = static_cast<uint16_t>(new_gyro_z_);
  }
}

}  // namespace seyond
