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

#include <memory>
#include <vector>
#include <string>
#include <mutex>
#include <utility>

#include <seyond/common/driver_param.hpp>
#include <seyond/correction/falcon_imu_adjustment.hpp>
#include <seyond/source/source.hpp>
#include <seyond/utils/buffer.hpp>
#include <seyond/utils/sync_queue.hpp>
#include <seyond/utils/priority_queue.hpp>

#ifdef ENABLE_CUDA
#include <seyond/parser_cuda/cuda_parser.hpp>
#include <seyond/parser_cuda/cuda_parser_factory.hpp>
#else
#include <seyond/parser/parser.hpp>
#include <seyond/parser/parser_factory.hpp>
#endif

#include <seyond/log/log.hpp>
#include <seyond/utils/crc.hpp>
#include <seyond/source/source_factory.hpp>
#include <seyond/msg/point_types.hpp>
#include <seyond/http_client/http_client.hpp>

namespace seyond {

template <typename T_PointCloud>
class LidarDriver {
 public:
  LidarDriver();
  ~LidarDriver();

  std::shared_ptr<T_PointCloud> getPointCloud();
  void freePointCloud(std::shared_ptr<T_PointCloud> cloud);
  void regPacketCallback(std::function<void(const uint8_t* pkt, size_t size)> pkt_cb);
  void regStatusPacketCallback(std::function<void(const InnoStatusPacket& status_packet)> status_pkt_cb);
  bool recordHVTable(std::vector<uint8_t>& file_content);

  bool getParamsFromServer(DriverParam& param);

  bool init(DriverParam& param);
  bool start();
  void stop();
  bool isSourceExitRecv() const;

 protected:
  std::shared_ptr<Buffer> packetGet(size_t size);
  void packetPut(std::shared_ptr<Buffer> pkt, bool prefer);

  std::shared_ptr<T_PointCloud> pointCloudGet();
  void pointCloudPut(std::shared_ptr<T_PointCloud> cloud);

  void processPacket();
  void internalProcessPacket(std::shared_ptr<Buffer> pkt);

  void processStatusPacket(std::shared_ptr<Buffer> pkt);

  void processMessagePacket(std::shared_ptr<Buffer> pkt);

  void publishFrame();

  DriverParam driver_param_;

  std::shared_ptr<HttpClient> http_client_ptr_;
  std::shared_ptr<Source> source_ptr_;

#ifdef ENABLE_CUDA
  std::shared_ptr<CudaParser<T_PointCloud>> parser_ptr_;
#else
  std::shared_ptr<Parser<T_PointCloud>> parser_ptr_;
#endif

  SyncQueue<std::shared_ptr<Buffer>> free_pkt_queue_;
  SyncQueue<std::shared_ptr<Buffer>> pkt_queue_;
  SyncQueue<std::shared_ptr<T_PointCloud>> free_cloud_queue_;
  SyncQueue<std::shared_ptr<T_PointCloud>> point_cloud_queue_;

  std::function<void(const uint8_t* pkt, size_t size)> pkt_cb_;
  std::function<void(const InnoStatusPacket& status_packet)> status_pkt_cb_;

  std::thread handle_thread_;
  std::atomic<bool> to_exit_handle_;
  std::atomic<bool> init_flag_;
  std::atomic<bool> start_flag_;

  std::atomic<bool> source_exit_status_;

  PriorityQueue misorder_queue_;
  bool is_first_packet_;
  uint64_t expected_idx_;
  uint16_t expected_sub_idx_;
  int32_t misorder_count_ = 0;

  std::condition_variable pkt_wait_cv_;
  std::mutex pkt_wait_mutex_;
  std::atomic<bool> is_waiting_for_packet_;
};

template <typename T_PointCloud>
LidarDriver<T_PointCloud>::LidarDriver()
  : to_exit_handle_(false),
    init_flag_(false),
    start_flag_(false),
    source_exit_status_(false),
    is_first_packet_(true),
    expected_idx_(0),
    expected_sub_idx_(0),
    is_waiting_for_packet_(true) {
}

template <typename T_PointCloud>
LidarDriver<T_PointCloud>::~LidarDriver() {
  stop();
}

template <typename T_PointCloud>
std::shared_ptr<T_PointCloud> LidarDriver<T_PointCloud>::getPointCloud() {
  return point_cloud_queue_.popWait();
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::freePointCloud(std::shared_ptr<T_PointCloud> cloud) {
  if (cloud.get() == nullptr) {
    return;
  }
  cloud->points.clear();
  free_cloud_queue_.push(cloud);
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::regPacketCallback(std::function<void(const uint8_t* pkt, size_t size)> pkt_cb) {
  pkt_cb_ = pkt_cb;
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::regStatusPacketCallback(
    std::function<void(const InnoStatusPacket& status_packet)> status_pkt_cb) {
  status_pkt_cb_ = status_pkt_cb;
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::recordHVTable(std::vector<uint8_t>& file_content) {
  if (!isCompactLidar(driver_param_.lidar_type)) {
    return true;
  }

  std::vector<uint8_t> anglehv_table;
  if (parser_ptr_) {
    parser_ptr_->getHVTable(anglehv_table);
    if (!anglehv_table.empty()) {
      file_content = std::move(anglehv_table);
      return true;
    }
  }

  if (http_client_ptr_) {
    if (http_client_ptr_->getAngleHVTable(anglehv_table)) {
      if (anglehv_table.size() < sizeof(InnoCommonHeader)) {
        SY_LOG_ERROR("HV table size(%zu) is too small", anglehv_table.size());
        return false;
      }
      const InnoCommonHeader *header = reinterpret_cast<const InnoCommonHeader *>(anglehv_table.data());
      if (anglehv_table.size() != header->size) {
        SY_LOG_ERROR("HV table size(%zu) mismatch with header size(%u)", anglehv_table.size(), header->size);
        return false;
      }
      if (!CRC::crc32c_check_header(header)) {
        SY_LOG_ERROR("CRC check failed for hv table");
        return false;
      }
      file_content = std::move(anglehv_table);
      return true;
    } else {
      SY_LOG_ERROR("Failed to get hv table");
    }
  } else {
    SY_LOG_ERROR("Http client is not initialized");
  }
  return false;
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::publishFrame() {
  std::shared_ptr<T_PointCloud> cloud = parser_ptr_->point_cloud_;
  if (cloud->points.size() > 0) {
    pointCloudPut(cloud);
    parser_ptr_->point_cloud_ = pointCloudGet();
  }
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::getParamsFromServer(DriverParam &param) {
  if (!isLidarOnlineSource(param.source_type)) {
    return true;
  }
  SY_LOG_INFO("Get lidar info from server(%s:%d)",
              param.source_param.source_ip.c_str(), param.source_param.source_port);
  if (http_client_ptr_.get() == nullptr) {
    http_client_ptr_ = std::make_shared<HttpClient>(param);
  }

  return http_client_ptr_->getUdpConfig(param.source_param.udp_port, param.source_param.status_port,
                                        param.source_param.message_port, param.source_param.multicast_ip,
                                        param.source_param.host_ip);
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::init(DriverParam& param) {
  if (init_flag_) {
    return true;
  }

  driver_param_ = param;

  if (driver_param_.source_type == SourceType::PCAP_ONLINE ||
      driver_param_.source_type == SourceType::ONLINE_NO_HTTP) {
    // do nothing
  } else if (!driver_param_.source_param.pcap_file.empty()) {
    driver_param_.source_type = SourceType::PCAP_FILE;
  } else if (!driver_param_.source_param.raw_file.empty()) {
    driver_param_.source_type = SourceType::RAW_FILE;
  } else {
    driver_param_.source_type = SourceType::ONLINE;
  }

  // http client
  if (isLidarOnlineSource(driver_param_.source_type)) {
    if (http_client_ptr_.get() == nullptr) {
      http_client_ptr_ = std::make_shared<HttpClient>(driver_param_);
    }
    if (!getParamsFromServer(driver_param_)) {
      SY_LOG_ERROR("Failed to get params from server(%s:%d)",
                   driver_param_.source_param.source_ip.c_str(), driver_param_.source_param.source_port);
      http_client_ptr_.reset();
      return false;
    }
    int32_t pcs_enabled = 0;
    if (http_client_ptr_->getPcsStatus(pcs_enabled)) {
      if (pcs_enabled == 0) {
        SY_LOG_WARN("PCS is not enabled on lidar(%s), please enable it", driver_param_.source_param.source_ip.c_str());
      }
    }
  }

  // source
  source_ptr_ = SourceFactory::createSource(driver_param_.source_type, driver_param_.source_param);
  if (source_ptr_.get() == nullptr) {
    SY_LOG_ERROR("Failed to create source for source type: %s",
                 sourceTypeToStr(driver_param_.source_type).c_str());
    return false;
  }

  source_ptr_->regCallback(
      std::bind(&LidarDriver<T_PointCloud>::packetGet, this, std::placeholders::_1),
      std::bind(&LidarDriver<T_PointCloud>::packetPut, this, std::placeholders::_1, std::placeholders::_2));

  uint32_t item_type = INNO_ITEM_TYPE_NONE;
  source_ptr_->getItemType(item_type);
  driver_param_.lidar_type = itemToLidarType(item_type);
  if (item_type == INNO_ITEM_TYPE_NONE) {
    driver_param_.print();
    SY_LOG_ERROR("Failed to get item type from source");
    return false;
  }
  driver_param_.print();
  param = driver_param_;  // update param

  if (driver_param_.lidar_type == LidarType::FALCON_K && http_client_ptr_) {
    http_client_ptr_->setFalconRingIdTableSend(1);
  }

  // parser
#ifdef ENABLE_CUDA
  SY_LOG_INFO("Initialize CUDA parser");
  parser_ptr_ = CudaParserFactory<T_PointCloud>::createCudaParser(driver_param_.lidar_type, driver_param_.parser_param);
#else
  parser_ptr_ = ParserFactory<T_PointCloud>::createParser(driver_param_.lidar_type, driver_param_.parser_param);
#endif

  if (parser_ptr_.get() == nullptr) {
    SY_LOG_ERROR("Failed to create parser for lidar type: %s",
                 lidarTypeToStr(driver_param_.lidar_type).c_str());
    return false;
  }

  // point cloud related
  parser_ptr_->point_cloud_ = pointCloudGet();
  parser_ptr_->regCallback(
      std::bind(&LidarDriver<T_PointCloud>::publishFrame, this));

  if (isLidarOnlineSource(driver_param_.source_type)) {
    std::vector<uint8_t> hv_table_content;
    if (recordHVTable(hv_table_content)) {
      parser_ptr_->initTableItem(hv_table_content.data(), hv_table_content.size());
    } else {
      SY_LOG_ERROR("Failed to get hv table from server");
      source_ptr_.reset();
      parser_ptr_.reset();
      http_client_ptr_.reset();
      return false;
    }
  }

  // init source
  if (!source_ptr_->init()) {
    SY_LOG_ERROR("Failed to init source");
    source_ptr_.reset();
    parser_ptr_.reset();
    http_client_ptr_.reset();
    return false;
  }

  init_flag_ = true;
  return true;
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::start() {
  if (start_flag_) {
    return true;
  }

  if (!init_flag_) {
    return false;
  }

  to_exit_handle_ = false;
  handle_thread_ = std::thread(std::bind(&LidarDriver<T_PointCloud>::processPacket, this));

  is_first_packet_ = true;
  source_exit_status_ = false;
  source_ptr_->start();

  start_flag_ = true;
  return true;
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::stop() {
  if (!start_flag_) {
    return;
  }

  source_ptr_->stop();
  source_exit_status_ = true;

  to_exit_handle_ = true;
  handle_thread_.join();

  // clear all points before next session
  parser_ptr_->resetPointCloud();
  pkt_queue_.clear();
  point_cloud_queue_.clear();
  misorder_queue_.clear();

  start_flag_ = false;
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::isSourceExitRecv() const {
  return source_exit_status_;
}

template <typename T_PointCloud>
std::shared_ptr<Buffer> LidarDriver<T_PointCloud>::packetGet(size_t size) {
  std::shared_ptr<Buffer> pkt = free_pkt_queue_.pop();
  if (pkt.get() != nullptr) {
    return pkt;
  }

  return std::make_shared<Buffer>(size);
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::packetPut(std::shared_ptr<Buffer> pkt, bool prefer) {
  if (!prefer) {
    if (pkt->statusCode() == ProducerStatus::PRODUCER_STATUS_EXIT) {
      // wait for all packets to be processed
      {
        std::unique_lock<std::mutex> lock(pkt_wait_mutex_);
        pkt_wait_cv_.wait(lock, [this]() { return is_waiting_for_packet_.load(); });
      }
#ifdef ENABLE_CUDA
      parser_ptr_->cudaDecodePacketData();
#endif
      publishFrame();
      source_exit_status_ = true;
    } else if (pkt->statusCode() == ProducerStatus::PRODUCER_STATUS_FILE_REPEAT) {
      is_first_packet_ = true;
      misorder_queue_.clear();
    }
    pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_NORMAL);
    free_pkt_queue_.push(pkt);
    return;
  }

  InnoCommonHeader *header_common = reinterpret_cast<InnoCommonHeader *>(pkt->buf());
  CommonPacketHeader *header = reinterpret_cast<CommonPacketHeader *>(pkt->buf());

  if (header_common->version.magic_number == kInnoMagicNumberStatusPacket) {
    processStatusPacket(pkt);
    free_pkt_queue_.push(pkt);
    return;
  }

  if (isMessageItem(header->type)) {
    processMessagePacket(pkt);
    free_pkt_queue_.push(pkt);
    return;
  }

  if (parser_ptr_->isTablePacketItem(header->type, pkt->dataSize())) {
    parser_ptr_->initTableItem(pkt->buf(), pkt->dataSize());
    pkt->resize(65536);  // resize to default size
    free_pkt_queue_.push(pkt);
    return;
  }

  if (!parser_ptr_->isPreferPacketItem(header->type)) {
    free_pkt_queue_.push(pkt);
    return;
  }

  PacketBuffer pkt_buf;
  pkt_buf.pkt = pkt;
  pkt_buf.idx = header->idx;
  pkt_buf.sub_idx = header->sub_idx;
  pkt_buf.is_last_sub_frame = (header->is_last_sub_frame == 1);

  auto next_expected = [&](PacketBuffer &candidate) {
    if (candidate.is_last_sub_frame) {
      expected_idx_ = candidate.idx + 1;
      expected_sub_idx_ = 0;
    } else {
      expected_idx_ = candidate.idx;
      expected_sub_idx_ = candidate.sub_idx + 1;
    }
  };

  auto process_ready_packets = [&]() {
    while (!misorder_queue_.empty()) {
      auto candidate = misorder_queue_.top();
      if (candidate.idx == expected_idx_ && candidate.sub_idx == expected_sub_idx_) {
        pkt_queue_.push(candidate.pkt);
        next_expected(candidate);
        misorder_queue_.pop();
      } else {
        break;
      }
    }
  };

  if (is_first_packet_ || (pkt_buf.idx == expected_idx_ &&  pkt_buf.sub_idx == expected_sub_idx_)) {
    next_expected(pkt_buf);
    is_first_packet_ = false;
    pkt_queue_.push(pkt_buf.pkt);
    process_ready_packets();
  } else {
    if ((pkt_buf.idx == expected_idx_ && pkt_buf.sub_idx > expected_sub_idx_) ||
        pkt_buf.idx > expected_idx_) {
      misorder_queue_.push(pkt_buf);
    } else {
      SY_LOG_WARN("Misorder packet, idx: %" PRIu64 ", sub_idx: %u, expected idx: %" PRIu64 ", expected sub_idx: %u",
                  pkt_buf.idx, pkt_buf.sub_idx, expected_idx_, expected_sub_idx_);
      if (pkt_buf.idx + 3 < expected_idx_) {
        misorder_count_ += 1;
        if (misorder_count_ > 5) {
          SY_LOG_WARN("Lidar may be rebooted, reset the index");
          misorder_count_ = 0;
          is_first_packet_ = true;
          misorder_queue_.clear();
        }
      }
      free_pkt_queue_.push(pkt_buf.pkt);
      return;
    }

    if (misorder_queue_.full()) {
      auto candidate = misorder_queue_.top();
      misorder_queue_.pop();
      pkt_queue_.push(candidate.pkt);
      next_expected(candidate);
      process_ready_packets();
    }
  }


  size_t sz = pkt_queue_.size();
  if (sz > driver_param_.config.packet_pool_max) {
    if (isOnlineSource(driver_param_.source_type)) {
      SY_LOG_ERROR("Packet pool is full, clear the pool");
      pkt_queue_.clear();
    } else {
      SY_LOG_DEBUG("Packet pool is full, wait for a while");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

template <typename T_PointCloud>
std::shared_ptr<T_PointCloud> LidarDriver<T_PointCloud>::pointCloudGet() {
  std::shared_ptr<T_PointCloud> cloud = free_cloud_queue_.pop();
  if (cloud.get() != nullptr) {
    return cloud;
  }

  std::shared_ptr<T_PointCloud> new_cloud = std::make_shared<T_PointCloud>();
  new_cloud->points.reserve(driver_param_.config.point_cloud_reserve_size);
  return new_cloud;
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::pointCloudPut(std::shared_ptr<T_PointCloud> cloud) {
  if (cloud.get() == nullptr) {
    return;
  }

  size_t sz = point_cloud_queue_.push(cloud);
  if (sz > driver_param_.config.point_cloud_pool_max) {
    if (isOnlineSource(driver_param_.source_type)) {
      SY_LOG_ERROR("Point cloud pool is full, clear the pool");
      point_cloud_queue_.clear();
    } else {
      SY_LOG_DEBUG("Point cloud pool is full, wait for a while");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}


template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::internalProcessPacket(std::shared_ptr<Buffer> pkt) {
  // parse packet
  parser_ptr_->processInnoDataPacket(pkt->buf(), pkt->dataSize());
  if (pkt_cb_) {
    pkt_cb_(pkt->buf(), pkt->dataSize());
  }
  free_pkt_queue_.push(pkt);
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::processPacket() {
  while (!to_exit_handle_) {
    std::shared_ptr<Buffer> pkt = pkt_queue_.popWait();
    if (pkt.get() == nullptr) {
      {
        std::unique_lock<std::mutex> lock(pkt_wait_mutex_);
        is_waiting_for_packet_ = true;
        pkt_wait_cv_.notify_all();
      }
      continue;
    }
    {
      std::unique_lock<std::mutex> lock(pkt_wait_mutex_);
      is_waiting_for_packet_ = false;
    }

    internalProcessPacket(pkt);
  }
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::processStatusPacket(std::shared_ptr<Buffer> pkt) {
  InnoStatusPacket status_packet{};
  if (pkt->dataSize() == sizeof(InnoStatusPacketV1)) {
    InnoStatusPacketV1 *v1_status_packet = reinterpret_cast<InnoStatusPacketV1 *>(pkt->buf());
    std::memcpy(&status_packet, v1_status_packet, sizeof(InnoStatusPacketV1));
  } else {
    status_packet = *reinterpret_cast<InnoStatusPacket *>(pkt->buf());
  }
  fix_falcon_imu_orientation(status_packet);
  if (status_pkt_cb_) {
    status_pkt_cb_(status_packet);
  }
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::processMessagePacket(std::shared_ptr<Buffer> pkt) {
  CommonPacketHeader *header = reinterpret_cast<CommonPacketHeader *>(pkt->buf());
  uint32_t msg_size = header->item_number * header->item_size;
  if (msg_size < sizeof(InnoMessageHeader)) {
    return;
  }
  uint32_t data_header_size = header->common.size - msg_size;
  InnoMessageHeader *msg_header = reinterpret_cast<InnoMessageHeader *>(pkt->buf() + data_header_size);

  if (msg_header->code == INNO_MESSAGE_CODE_NEW_START) {
    if (is_waiting_for_packet_) {
      SY_LOG_WARN("Lidar(%s) reboot detected, reset the index", driver_param_.source_param.source_ip.c_str());
      is_first_packet_ = true;
      misorder_queue_.clear();
    }
  }

  if (!driver_param_.config.enable_message_callback) {
    return;
  }

  uint32_t content_size = msg_size - sizeof(InnoMessageHeader);
  if (content_size == 0) {
    return;
  }
  std::string content(reinterpret_cast<const char *>(msg_header) + sizeof(InnoMessageHeader), content_size - 1);

  content = "Remote(" + driver_param_.source_param.source_ip + "): " + content;
  if (content.back() == '\n') {
    content.pop_back();
  }
  if (msg_header->level <= INNO_MESSAGE_LEVEL_ERROR) {
    SY_LOG_ERROR(content.c_str());
  } else if (msg_header->level <= INNO_MESSAGE_LEVEL_WARNING) {
    SY_LOG_WARN(content.c_str());
  }
}

}  // namespace seyond
