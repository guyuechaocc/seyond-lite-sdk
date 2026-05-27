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

#ifndef M_PI
#define M_PI       3.14159265358979323846   // pi
#endif

namespace seyond {

static const uint16_t kInnoMagicNumberDataPacket = 0x176A;
static const uint16_t kInnoMagicNumberStatusPacket = 0x186B;

static const uint32_t kInnoAngleUnitPerPiRad = 32768;
static const double kRadPerInnoAngleUnit = M_PI / kInnoAngleUnitPerPiRad;
static const double kInnoAngleUnitPerDegree = kInnoAngleUnitPerPiRad / 180.0;

static const double kInnoDistanceUnitPerMeter200 = 200.0;
static const double kMeterPerInnoDistanceUnit200 = 1.0 / kInnoDistanceUnitPerMeter200;

static const double kInnoDistanceUnitPerMeter400 = 400.0;
static const double kMeterPerInnoDistanceUnit400 = 1.0 / kInnoDistanceUnitPerMeter400;

static const uint32_t SnSize = 16;
static const uint32_t ChannelNumber = 4;
static const uint32_t HWNumberSize = 3;

static const int kPolygonMaxFacets = 4;
static const int kPolygonTableSize = 65;
static const int kPolygonMinAngle = -8192;

static const int kGalvoTableSize = 10;
static const int kGalvoMinAngle = -1152;

static const uint32_t kXZSize = 2;
static const uint32_t kXYZSize = 3;
static const int kVTableSize = 16;
static const int kHTableSize = 64;

static const uint32_t kVTableEffeHalfSize = 6;
static const uint32_t kHTableEffeHalfSize = 22;

static const uint32_t kHRobinTableEffeHalfSize = 27;
static const uint32_t kTableShift = 9;
static const uint32_t kTableStep = (1 << kTableShift);
static const uint32_t kTableHalfStep = 1 << (kTableShift - 1);
static const uint32_t kTableMask = kTableStep - 1;

static const int kEncoderTableShift = 8;
static const int kEncoderTableMask = 255;
static const int kEncoderTableStep = 256;

static const uint32_t kInnoChannelNumberBit = 2;
static const uint32_t kInnoChannelNumber = (1 << kInnoChannelNumberBit);
static const uint32_t kInnoCompactChannelNumberBit = 3;
static const uint32_t kInnoCompactChannelNumber = 1 << kInnoCompactChannelNumberBit;
static const int kMaxReceiverInSet = kInnoCompactChannelNumber;

#pragma pack(push, 1)

typedef struct {
  uint16_t magic_number;
  uint8_t major_version;
  uint8_t minor_version;
  uint16_t fw_sequence;
} InnoCommonVersion;
static_assert(sizeof(InnoCommonVersion) == 6, "InnoCommonVersion size mismatch");

typedef struct {
  /* 6 bytes */
  InnoCommonVersion version;

  /* 4 bytes, cover every thing except checksum */
  uint32_t checksum;

  /* 4 bytes */
  uint32_t size;

  /* 2 bytes */
  uint8_t source_id : 4;           /* up to 16 different LiDAR source */
  uint8_t timestamp_sync_type : 4; /* enum InnoTimestampSyncType      */
  uint8_t lidar_type;          /* enum InnoLidarType */
  /* 8 bytes */
  double ts_start_us; /* epoch time of start of frame, in micro-sec */

  /* 2 bytes */
  uint8_t lidar_mode;        /* enum InnoLidarMode    */
  uint8_t lidar_status;      /* enum InnoLidarStatus  */
} InnoCommonHeader;
static_assert(sizeof(InnoCommonHeader) == 26, "InnoCommonHeader size mismatch");

typedef struct {
  uint64_t faults;           /* fid id 0-63 */
  uint32_t extended_faults;  /* fid id 64-95 */
} InnoStatusInFaults;
static_assert(sizeof(InnoStatusInFaults) == 12, "InnoStatusInFaults size mismatch");

typedef struct {
  uint32_t faults;           /* fid id 96-127 */
} InnoStatusExFaults;
static_assert(sizeof(InnoStatusExFaults) == 4, "InnoStatusExFaults size mismatch");

/* 320 bytes InnoStatusCounters */
typedef struct {
  uint64_t point_data_packet_sent;
  uint64_t point_sent;
  uint64_t message_packet_sent;
  uint64_t raw_data_read;
  uint64_t total_frame;
  uint64_t total_polygon_rotation;
  uint64_t total_polygon_facet;
  uint32_t power_up_time_in_second;
  uint32_t process_up_time_in_second;
  uint32_t lose_ptp_sync;
  uint32_t bad_data[4];
  uint32_t data_drop[8];
  uint32_t in_signals[8];
  uint16_t latency_10us_average[6];
  uint16_t latency_10us_variation[6];
  uint16_t latency_10us_max[6];
  uint32_t big_latency_frame;
  uint32_t bad_frame;
  uint32_t big_gap_frame;
  uint32_t small_gap_frame;
  uint16_t cpu_percentage;
  uint16_t mem_percentage;
  uint16_t motor[5];  /* std,min,max1,max2 */
  uint16_t galvo[5];  /* std,min,max1,max2 */
  uint16_t netstat_rx_speed_kBps;
  uint16_t netstat_tx_speed_kBps;
  uint16_t netstat_rx_drop;
  uint16_t netstat_tx_drop;
  uint16_t netstat_rx_err;
  uint16_t netstat_tx_err;
  uint16_t sys_cpu_percentage[4];
  uint32_t lifelong_uptime;
  uint32_t reserved[18];
} InnoStatusCounters;
static_assert(sizeof(InnoStatusCounters) == 320, "InnoStatusCounters size mismatch");

/* 192 bytes InnoStatusSensorReadings */
typedef struct {
  int16_t temperature_fpga_10th_c;
  int16_t temperature_laser_10th_c;
  int16_t temperature_adc_10th_c;
  int16_t temperature_board_10th_c;
  int16_t temperature_det_10th_c[4];
  int16_t temperature_other_10th_c[3];
  uint16_t heater_current_ma;

  uint32_t motor_rpm_1000th;          /* polygon rpm * 1000   */
  uint32_t galvo_fpm_1000th;          /* frame per min * 1000 */
  uint64_t motor_rotation_total;
  uint64_t galvo_round_total;
  uint16_t moisture_index[2];         /* moisture index        */
  uint16_t window_blockage_index[2];  /* window blockage index */
  uint16_t motor[6];  /* ma */
  uint16_t galvo[6];  /* ma */
  uint16_t laser[6];  /* ma */
  uint16_t galvo_status_client;        /* set in client sdk */
  uint16_t galvo_offset_angle_client;  /* set in client sdk */

  /* motor voltage, unit is 1mV(millivolt) */
  uint32_t motor_dc_bus_voltage;
  uint16_t motor_speed_control_err;
  uint16_t galvo_position_control_err;
  /* lidar unit current, unit is 1mA(milliampere) */
  uint16_t unit_current;
  /* channel apd, unit is 10mV(millivolt) */
  uint16_t apd_bias_feedback[4];
  uint16_t accel_x;
  uint16_t accel_y;
  uint16_t accel_z;
  uint16_t gyro_x;
  uint16_t gyro_y;
  uint16_t gyro_z;
  int32_t accel_unit_x;
  int32_t accel_unit_y;
  int32_t accel_unit_z;
  int32_t gyro_unit_x;
  int32_t gyro_unit_y;
  int32_t gyro_unit_z;
  uint16_t gyro_temp;
  uint64_t imu_ts_nsec;
  uint16_t reserved[16];
} InnoStatusSensorReadings;
static_assert(sizeof(InnoStatusSensorReadings) == 192, "InnoStatusSensorReadings size mismatch");

typedef struct {
  InnoCommonHeader common;

  uint64_t idx;  /* global index of all InnoStatusPacket */

  uint8_t status_packet_interval_ms;  /* status packet send interval in ms    */
  uint8_t pre_lidar_mode;             /* previous InnoLidarMode               */
  uint16_t in_transition_mode_ms;  /* time (ms), LiDAR in the transition mode */

  char sn[SnSize];                /* lidar serial number */
  uint16_t fault_version;
  uint16_t ref_count_enough_ts_ms;
  uint16_t ref_intensity[ChannelNumber]; /* average reference intensity */
  uint8_t hw_num[HWNumberSize];
  uint8_t reserved;

  InnoStatusInFaults in_faults;           /* fault id 0~95 */
  InnoStatusExFaults ex_faults;           /* fault id 96~127 */
  InnoStatusCounters counters;
  InnoStatusSensorReadings sensor_readings;

  InnoStatusInFaults in_faults2;
  uint64_t extend_reserved[8];          /* 64 byte */
} InnoStatusPacket;
static_assert(sizeof(InnoStatusPacket) == 674, "InnoStatusPacket size mismatch");

typedef struct {
  InnoCommonHeader common;

  uint64_t idx; /* global index of all InnoStatusPacket */

  uint8_t status_packet_interval_ms; /* status packet send interval in ms    */
  uint8_t pre_lidar_mode;            /* previous InnoLidarMode               */
  uint16_t in_transition_mode_ms;    /* time (ms), LiDAR in the transition mode */

  char sn[SnSize]; /* lidar serial number */
  uint16_t fault_version;
  uint16_t ref_count_enough_ts_ms;
  uint16_t ref_intensity[ChannelNumber];
  uint32_t reserved;

  InnoStatusInFaults in_faults;
  InnoStatusExFaults ex_faults;
  InnoStatusCounters counters;
  InnoStatusSensorReadings sensor_readings;
} InnoStatusPacketV1;
static_assert(sizeof(InnoStatusPacketV1) == 598, "InnoStatusPacketV1 size mismatch");

typedef struct {
  InnoCommonHeader common;

  /* 12 bytes */
  uint64_t idx;     /* frame index, start from 0                     */
  uint16_t sub_idx; /* sub-frame index, start from 0 for every frame */
  uint16_t sub_seq; /* sequence of InnoDataPacket, start from 0     */

  /* 10 byte */
  /* type in enum InnoItemType, each type uses independent global idx */
  uint32_t type : 8;
  uint32_t item_number : 24; /* max 4 * 1024 * 1024               */
  uint16_t item_size;        /* max 65535, 0 means variable size  */
  uint32_t topic;            /* reserved                          */

  /* 2 bytes */
  uint16_t scanner_direction : 1;  /* 0: top->bottom, 1: bottom->top          */
  uint16_t use_reflectance : 1;    /* 0: intensity mode, 1: reflectance mode  */
  uint16_t multi_return_mode : 3;  /* ... */
  uint16_t confidence_level : 2;   /* 0: no confidence, 3: higest             */
  uint16_t is_last_sub_frame : 1;  /* 1: the last sub frame of a frame        */
  uint16_t is_last_sequence : 1;   /* 1: the last piece of a sub frame        */
  uint16_t has_tail : 1;           /* has additional tail struct after points */
  uint16_t frame_sync_locked : 1;  /* 1: frame sync has locked                */
  uint16_t is_first_sub_frame : 1; /* 1: the first sub frame of a frame      */
  uint16_t last_four_channel : 1;
  uint16_t long_distance_mode : 1; /* lidar work in long distance mode,only for falconk */
  uint16_t reserved_flag : 2;      /* all 0 */
} CommonPacketHeader;
static_assert(sizeof(CommonPacketHeader) == 50, "CommonPacketHeader size mismatch");

typedef struct {
  uint32_t size;  // size of the whole InnoMessage, size of content + sizeof(InnoMessageHeader)
  uint32_t src;
  uint64_t id;
  uint32_t level;      /* enum InnoMessageLevel */
  uint32_t code;       /* message code          */
  int32_t reserved[4]; /* all 0                 */
} InnoMessageHeader;
static_assert(sizeof(InnoMessageHeader) == 40, "InnoMessageHeader size mismatch");

typedef struct {
  int16_t v_angle;
  int16_t h_angle;
} InnoBlockAngles;
static_assert(sizeof(InnoBlockAngles) == 4, "InnoBlockAngles size mismatch");

typedef struct {
  /* 2 byte */
  uint8_t major_version;
  uint8_t minor_version;
} InnoAngleHVTableVersion;
static_assert(sizeof(InnoAngleHVTableVersion) == 2, "InnoAngleHVTableVersion size mismatch");

typedef struct {
  InnoAngleHVTableVersion version_number;
  uint64_t id;
} InnoAngleHVTableHeader;
static_assert(sizeof(InnoAngleHVTableHeader) == 10, "InnoAngleHVTableHeader size mismatch");

typedef struct {
  uint8_t table[256];
} InnoRingIdTable;
static_assert(sizeof(InnoRingIdTable) == 256, "InnoRingIdTable size mismatch");

#pragma pack(pop)


}  // namespace seyond
