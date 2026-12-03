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

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <seyond/log/log.hpp>
#include <seyond/common/common_header.hpp>
#include <seyond/driver/lidar_driver.hpp>


namespace py = pybind11;

class LidarDriverWrapper : public seyond::LidarDriver<seyond::LidarPointCloud<seyond::LidarPoint>> {
 public:
  seyond::LidarPointCloud<seyond::LidarPoint> getPointCloudCopy() {
    std::shared_ptr<seyond::LidarPointCloud<seyond::LidarPoint>> cloud = this->getPointCloud();
    if (cloud.get() == nullptr) {
      SY_LOG_WARN("No point cloud available");
      return seyond::LidarPointCloud<seyond::LidarPoint>();
    }
    seyond::LidarPointCloud<seyond::LidarPoint> cloud_copy = *cloud;
    freePointCloud(cloud);
    return cloud_copy;
  }

  std::vector<uint8_t> getPacketCopy() {
    return copy_pkt_queue_.popWait();
  }

  void regPacketCopyCallbackback() {
    cur_pkt_buffer_.resize(65536);
    this->regPacketCallback([this](const uint8_t* pkt, size_t size) {
        // packet concat copy
        if (size + cur_pkt_size_ > 65536) {
            size_t sz = copy_pkt_queue_.push(
                std::vector<uint8_t>(cur_pkt_buffer_.data(), cur_pkt_buffer_.data() + cur_pkt_size_));
            if (sz > 1000) {
                SY_LOG_WARN("Packet copy queue size is %zu, too many packets", sz);
                copy_pkt_queue_.clear();
            }
            cur_pkt_size_ = 0;
        }
        std::memcpy(cur_pkt_buffer_.data() + cur_pkt_size_, pkt, size);
        cur_pkt_size_ += size;

        // single packet copy
        // std::vector<uint8_t> pkt_copy(pkt, pkt + size);
        // size_t sz = copy_pkt_queue_.push(std::move(pkt_copy));
        // if (sz > 1000) {
        //   SY_LOG_WARN("Packet copy queue size is %zu, too many packets", sz);
        //   copy_pkt_queue_.clear();
        // }
    });
  }

 private:
    seyond::SyncQueue<std::vector<uint8_t>> copy_pkt_queue_;
    std::vector<uint8_t> cur_pkt_buffer_;
    uint64_t cur_pkt_size_ = 0;
};


PYBIND11_MODULE(seyond_driver, m) {
    m.doc() = "Seyond Lidar Driver Python Bindings";


    // Logger setup
    seyond::Logger::getInstance().setLogLevel(seyond::LogLevel::LOG_LEVEL_DEBUG);
    seyond::Logger::getInstance().setDefaultLogCallback();

    // Enums
    py::enum_<seyond::SourceType>(m, "SourceType")
        .value("UNKNOWN_SOURCE", seyond::SourceType::UNKNOWN_SOURCE)
        .value("ONLINE", seyond::SourceType::ONLINE)
        .value("ONLINE_NO_HTTP", seyond::SourceType::ONLINE_NO_HTTP)
        .value("PCAP_FILE", seyond::SourceType::PCAP_FILE)
        .value("PCAP_ONLINE", seyond::SourceType::PCAP_ONLINE)
        .value("RAW_FILE", seyond::SourceType::RAW_FILE)
        .export_values();

    py::enum_<seyond::LidarType>(m, "LidarType")
        .value("UNKNOWN_LIDAR", seyond::LidarType::UNKNOWN_LIDAR)
        .value("FALCON_K", seyond::LidarType::FALCON_K)
        .value("ROBIN_W_GENERIC", seyond::LidarType::ROBIN_W_GENERIC)
        .value("ROBIN_W_1_4", seyond::LidarType::ROBIN_W_1_4)
        .value("ROBIN_E_LITE", seyond::LidarType::ROBIN_E_LITE)
        .value("ROBIN_E2X", seyond::LidarType::ROBIN_E2X)
        .value("ROBIN_E2", seyond::LidarType::ROBIN_E2)
        .value("HUMMINGBIRD_D1", seyond::LidarType::HUMMINGBIRD_D1)
        .export_values();

    // Structs
    py::class_<seyond::SourceParam>(m, "SourceParam")
        .def(py::init<>())
        .def_readwrite("source_ip", &seyond::SourceParam::source_ip)
        .def_readwrite("source_port", &seyond::SourceParam::source_port)
        .def_readwrite("udp_port", &seyond::SourceParam::udp_port)
        .def_readwrite("status_port", &seyond::SourceParam::status_port)
        .def_readwrite("message_port", &seyond::SourceParam::message_port)
        .def_readwrite("multicast_ip", &seyond::SourceParam::multicast_ip)
        .def_readwrite("host_ip", &seyond::SourceParam::host_ip)
        .def_readwrite("pcap_file", &seyond::SourceParam::pcap_file)
        .def_readwrite("raw_file", &seyond::SourceParam::raw_file)
        .def_readwrite("file_loop", &seyond::SourceParam::file_loop)
        .def_readwrite("speed_control", &seyond::SourceParam::speed_control);

    py::class_<seyond::TransformParam>(m, "TransformParam")
        .def(py::init<>())
        .def_readwrite("x", &seyond::TransformParam::x)
        .def_readwrite("y", &seyond::TransformParam::y)
        .def_readwrite("z", &seyond::TransformParam::z)
        .def_readwrite("roll", &seyond::TransformParam::roll)
        .def_readwrite("pitch", &seyond::TransformParam::pitch)
        .def_readwrite("yaw", &seyond::TransformParam::yaw);

    py::class_<seyond::ParserParam>(m, "ParserParam")
        .def(py::init<>())
        .def_readwrite("hv_table_file", &seyond::ParserParam::hv_table_file)
        .def_readwrite("coordinate_system", &seyond::ParserParam::coordinate_system)
        .def_readwrite("transform_param", &seyond::ParserParam::transform_param);

    py::class_<seyond::DriverConfig>(m, "DriverConfig")
        .def(py::init<>())
        .def_readwrite("packet_pool_max", &seyond::DriverConfig::packet_pool_max)
        .def_readwrite("point_cloud_pool_max", &seyond::DriverConfig::point_cloud_pool_max)
        .def_readwrite("point_cloud_reserve_size", &seyond::DriverConfig::point_cloud_reserve_size)
        .def_readwrite("http_request_retry_times", &seyond::DriverConfig::http_request_retry_times)
        .def_readwrite("enable_message_callback", &seyond::DriverConfig::enable_message_callback);

    py::class_<seyond::DriverParam>(m, "DriverParam")
        .def(py::init<>())
        .def_readwrite("lidar_type", &seyond::DriverParam::lidar_type)
        .def_readwrite("source_type", &seyond::DriverParam::source_type)
        .def_readwrite("source_param", &seyond::DriverParam::source_param)
        .def_readwrite("parser_param", &seyond::DriverParam::parser_param)
        .def_readwrite("config", &seyond::DriverParam::config);

    // LidarPointCloud and LidarPoint
    py::class_<seyond::LidarPoint>(m, "LidarPoint")
        .def(py::init<>())
        .def_readwrite("x", &seyond::LidarPoint::x)
        .def_readwrite("y", &seyond::LidarPoint::y)
        .def_readwrite("z", &seyond::LidarPoint::z)
        .def_readwrite("h_angle", &seyond::LidarPoint::h_angle)
        .def_readwrite("v_angle", &seyond::LidarPoint::v_angle)
        .def_readwrite("radius", &seyond::LidarPoint::radius)
        .def_readwrite("intensity", &seyond::LidarPoint::intensity)
        .def_readwrite("scan_id", &seyond::LidarPoint::scan_id)
        .def_readwrite("scan_idx", &seyond::LidarPoint::scan_idx)
        .def_readwrite("facet", &seyond::LidarPoint::facet)
        .def_readwrite("channel", &seyond::LidarPoint::channel)
        .def_readwrite("in_roi", &seyond::LidarPoint::in_roi)
        .def_readwrite("elongation", &seyond::LidarPoint::elongation)
        .def_readwrite("is_2nd_return", &seyond::LidarPoint::is_2nd_return)
        .def_readwrite("multi_return", &seyond::LidarPoint::multi_return)
        .def_readwrite("confidence_level", &seyond::LidarPoint::confidence_level)
        .def_readwrite("timestamp", &seyond::LidarPoint::timestamp);

    py::class_<seyond::LidarPointCloud<seyond::LidarPoint>>(m, "LidarPointCloud")
        .def(py::init<>())
        .def_readwrite("index", &seyond::LidarPointCloud<seyond::LidarPoint>::index)
        .def_readwrite("timestamp", &seyond::LidarPointCloud<seyond::LidarPoint>::timestamp)
        .def_readwrite("is_complete", &seyond::LidarPointCloud<seyond::LidarPoint>::is_complete)
        .def_readwrite("lossed_packets", &seyond::LidarPointCloud<seyond::LidarPoint>::lossed_packets)
        .def_readwrite("expected_packets", &seyond::LidarPointCloud<seyond::LidarPoint>::expected_packets)
        .def_readwrite("points", &seyond::LidarPointCloud<seyond::LidarPoint>::points)
        .def("pointsNum", &seyond::LidarPointCloud<seyond::LidarPoint>::pointsNum);

    // LidarDriver
    py::class_<LidarDriverWrapper>(m, "LidarDriver")
        .def(py::init<>())
        .def("init", &LidarDriverWrapper::init)
        .def("start", &LidarDriverWrapper::start)
        .def("stop", &LidarDriverWrapper::stop)
        .def("getPacketCopy", &LidarDriverWrapper::getPacketCopy)
        .def("regPacketCopyCallbackback", &LidarDriverWrapper::regPacketCopyCallbackback)
        .def("getPointCloudCopy", &LidarDriverWrapper::getPointCloudCopy)
        .def("freePointCloud", &LidarDriverWrapper::freePointCloud)
        .def("isSourceExitRecv", &LidarDriverWrapper::isSourceExitRecv);
}
