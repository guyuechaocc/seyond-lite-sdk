/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

#pragma once

#include <memory>
#include <vector>
#include <string>
#include <mutex>
#include <utility>

#include <seyond/common/driver_param.hpp>
#include <seyond/source/source.hpp>
#include <seyond/utils/buffer.hpp>
#include <seyond/utils/sync_queue.hpp>
#include <seyond/utils/priority_queue.hpp>

#include <seyond/parser/parser.hpp>

#include <seyond/log/log.hpp>
#include <seyond/utils/crc.hpp>
#include <seyond/parser/parser_factory.hpp>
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
  bool recordHVTable(std::vector<uint8_t>& file_content);

  void getStatusInfo(InnoStatusPacket& status_packet);

  bool getParamsFromServer(DriverParam& param);

  bool init(DriverParam& param);
  bool start();
  void stop();
  bool isSourceExitRecv() const;

  void directPushPacket(const uint8_t* data, size_t size);

 private:
  std::shared_ptr<Buffer> packetGet(size_t size);
  void packetPut(std::shared_ptr<Buffer> pkt, bool prefer);

  std::shared_ptr<T_PointCloud> pointCloudGet();
  void pointCloudPut(std::shared_ptr<T_PointCloud> cloud);

  void processPacket();
  void internalProcessPacket(std::shared_ptr<Buffer> pkt);

  void updateStatusInfo(std::shared_ptr<Buffer> pkt);

  void processMessagePacket(std::shared_ptr<Buffer> pkt);

  void publishFrame();

  DriverParam driver_param_;

  std::shared_ptr<HttpClient> http_client_ptr_;
  std::shared_ptr<Source> source_ptr_;
  std::shared_ptr<Parser<T_PointCloud>> parser_ptr_;
  SyncQueue<std::shared_ptr<Buffer>> free_pkt_queue_;
  SyncQueue<std::shared_ptr<Buffer>> pkt_queue_;
  SyncQueue<std::shared_ptr<T_PointCloud>> free_cloud_queue_;
  SyncQueue<std::shared_ptr<T_PointCloud>> point_cloud_queue_;

  std::function<void(const uint8_t* pkt, size_t size)> pkt_cb_;

  std::thread handle_thread_;
  bool to_exit_handle_;
  bool init_flag_;
  bool start_flag_;

  bool source_exit_status_;

  std::mutex status_mutex_;
  InnoStatusPacket current_status_packet_{};

  PriorityQueue misorder_queue_;
  bool is_first_packet_;
  uint64_t expected_idx_;
  uint16_t expected_sub_idx_;

  std::condition_variable pkt_wait_cv_;
  std::mutex pkt_wait_mutex_;
  bool is_waiting_for_packet_;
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
  cloud->points_num = 0;
  free_cloud_queue_.push(cloud);
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::regPacketCallback(std::function<void(const uint8_t* pkt, size_t size)> pkt_cb) {
  pkt_cb_ = pkt_cb;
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
    if (http_client_ptr_->get_hv_table(anglehv_table)) {
      const InnoCommonHeader *header = reinterpret_cast<const InnoCommonHeader *>(anglehv_table.data());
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
    cloud->points_num = static_cast<uint32_t>(cloud->points.size());
    pointCloudPut(cloud);
    parser_ptr_->point_cloud_ = pointCloudGet();
  }
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::getParamsFromServer(DriverParam &param) {
  if (!isOnlineSource(param.source_type)) {
    return true;
  }
  SY_LOG_INFO("Get lidar info from server(%s:%d)",
              param.source_param.source_ip.c_str(), param.source_param.source_port);
  if (http_client_ptr_.get() == nullptr) {
    http_client_ptr_ = std::make_shared<HttpClient>(param.source_param);
  }

  return http_client_ptr_->get_udp_ports_ip(param.source_param.udp_port, param.source_param.status_port,
                                            param.source_param.message_port, param.source_param.multicast_ip,
                                            param.source_param.host_ip);
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::init(DriverParam& param) {
  if (init_flag_) {
    return true;
  }

  driver_param_ = param;

  if (driver_param_.source_type == SourceType::PCAP_ONLINE) {
    // do nothing
  } else if (!driver_param_.source_param.pcap_file.empty()) {
    driver_param_.source_type = SourceType::PCAP_FILE;
  } else if (!driver_param_.source_param.raw_file.empty()) {
    driver_param_.source_type = SourceType::RAW_FILE;
  } else {
    driver_param_.source_type = SourceType::ONLINE;
  }

  // http client
  if (isOnlineSource(driver_param_.source_type)) {
    if (http_client_ptr_.get() == nullptr) {
      http_client_ptr_ = std::make_shared<HttpClient>(driver_param_.source_param);
    }
    if (!getParamsFromServer(driver_param_)) {
      SY_LOG_ERROR("Failed to get params from server(%s:%d)",
                   driver_param_.source_param.source_ip.c_str(), driver_param_.source_param.source_port);
      return false;
    }
    int32_t pcs_enabled = 0;
    if (http_client_ptr_->get_pcs_enabled(pcs_enabled)) {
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
    http_client_ptr_->set_falcon_ring_id_table(1);
  }

  // parser
  parser_ptr_ = ParserFactory<T_PointCloud>::createParser(driver_param_.lidar_type, driver_param_.parser_param);
  if (parser_ptr_.get() == nullptr) {
    SY_LOG_ERROR("Failed to create parser for lidar type: %s",
                 lidarTypeToStr(driver_param_.lidar_type).c_str());
    return false;
  }

  // point cloud related
  parser_ptr_->point_cloud_ = pointCloudGet();
  parser_ptr_->regCallback(
      std::bind(&LidarDriver<T_PointCloud>::publishFrame, this));

  if (driver_param_.source_type == SourceType::ONLINE) {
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

  to_exit_handle_ = true;
  handle_thread_.join();

  // clear all points before next session
  if (parser_ptr_->point_cloud_) {
    parser_ptr_->point_cloud_->points.clear();
  }

  start_flag_ = false;
}

template <typename T_PointCloud>
bool LidarDriver<T_PointCloud>::isSourceExitRecv() const {
  return source_exit_status_;
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::directPushPacket(const uint8_t *data, size_t size) {
  if (parser_ptr_.get() == nullptr) {
    // 1) get item_type
    CommonPacketHeader *header = reinterpret_cast<CommonPacketHeader *>(const_cast<uint8_t *>(data));
    uint32_t item_type = header->type;
    driver_param_.lidar_type = itemToLidarType(item_type);
    // 2) create parser
    parser_ptr_ =
        ParserFactory<T_PointCloud>::createParser(driver_param_.lidar_type, driver_param_.parser_param);
    parser_ptr_->point_cloud_ = pointCloudGet();
    parser_ptr_->regCallback(std::bind(&LidarDriver<T_PointCloud>::publishFrame, this));
  }
  parser_ptr_->processInnoDataPacket(data, size);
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
  constexpr static int PACKET_POOL_MAX = 1024;

  if (!prefer) {
    if (pkt->statusCode() == ProducerStatus::PRODUCER_STATUS_EXIT) {
      // wait for all packets to be processed
      {
        std::unique_lock<std::mutex> lock(pkt_wait_mutex_);
        pkt_wait_cv_.wait(lock, [this]() { return is_waiting_for_packet_; });
      }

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
    updateStatusInfo(pkt);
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
      SY_LOG_WARN("Misorder packet, idx: %u, sub_idx: %u, expected idx: %u, expected sub_idx: %u",
                  pkt_buf.idx, pkt_buf.sub_idx, expected_idx_, expected_sub_idx_);
      if (pkt_buf.idx + 3 < expected_idx_) {
        static int32_t count = 0;
        count += 1;
        if (count > 5) {
          SY_LOG_ERROR("Lidar may be rebooted, reset the index");
          count = 0;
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
  if (sz > PACKET_POOL_MAX) {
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

  return std::make_shared<T_PointCloud>();
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::pointCloudPut(std::shared_ptr<T_PointCloud> cloud) {
  constexpr static int POINT_CLOUD_POOL_MAX = 100;

  if (cloud.get() == nullptr) {
    return;
  }

  size_t sz = point_cloud_queue_.push(cloud);
  if (sz > POINT_CLOUD_POOL_MAX) {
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
void LidarDriver<T_PointCloud>::updateStatusInfo(std::shared_ptr<Buffer> pkt) {
  if (pkt->dataSize() == sizeof(InnoStatusPacketV1)) {
    InnoStatusPacketV1 *status_packet = reinterpret_cast<InnoStatusPacketV1 *>(pkt->buf());
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      std::memcpy(&current_status_packet_, status_packet, sizeof(InnoStatusPacketV1));
    }
  } else {
    InnoStatusPacket *status_packet = reinterpret_cast<InnoStatusPacket *>(pkt->buf());
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      current_status_packet_ = *status_packet;
    }
  }
}

template <typename T_PointCloud>
void LidarDriver<T_PointCloud>::getStatusInfo(InnoStatusPacket& status_packet) {
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_packet = current_status_packet_;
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
  uint32_t content_size = msg_size - sizeof(InnoMessageHeader);
  std::string content(reinterpret_cast<const char *>(msg_header) + sizeof(InnoMessageHeader), content_size - 1);

  if (msg_header->code == INNO_MESSAGE_CODE_NEW_START) {
    if (is_waiting_for_packet_) {
      SY_LOG_WARN("Lidar(%s) reboot detected, reset the index", driver_param_.source_param.source_ip.c_str());
      is_first_packet_ = true;
      misorder_queue_.clear();
    }
  }

  if (!driver_param_.enable_message_callback) {
    return;
  }

  content = "Remote(" + driver_param_.source_param.source_ip + "): " + content;
  if (content[content.size() - 1] == '\n') {
    content.pop_back();
  }
  if (msg_header->level <= INNO_MESSAGE_LEVEL_ERROR) {
    SY_LOG_ERROR(content.c_str());
  } else if (msg_header->level <= INNO_MESSAGE_LEVEL_WARNING) {
    SY_LOG_WARN(content.c_str());
  }
}

}  // namespace seyond
