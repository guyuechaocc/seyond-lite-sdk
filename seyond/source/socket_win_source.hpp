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

#include <winsock2.h>
#include <ws2tcpip.h>

#include <vector>
#include <set>
#include <cstring>
#include <memory>
#include <cstddef>

#include <seyond/source/source.hpp>

namespace seyond {
class SocketSource : public Source {
 public:
  explicit SocketSource(const SourceParam& param);
  ~SocketSource() override;

  bool init() override;
  bool start() override;
  void stop() override;
  void getItemType(uint32_t& item_type) override;

 private:
  void recvPacket(uint32_t index, bool check_type = false);
  int createSocket(uint16_t port, std::string& multicast_ip, std::string& host_ip);

  std::vector<int> socket_fds_;
  std::vector<std::thread> recv_threads_;
  uint32_t item_type_{INNO_ITEM_TYPE_NONE};

  std::chrono::system_clock::time_point check_type_start_time_;
};

inline SocketSource::SocketSource(const SourceParam& param) : Source(param) {
}

inline SocketSource::~SocketSource() {
  stop();
  for (size_t i = 0; i < socket_fds_.size(); ++i) {
    if (recv_threads_[i].joinable()) {
      recv_threads_[i].join();
    }
    if (socket_fds_[i] != -1) {
      closesocket(socket_fds_[i]);
      socket_fds_[i] = -1;
    }
  }
}

inline bool SocketSource::init() {
  if (init_flag_) {
    return true;
  }

  if (source_param_.udp_port == 0) {
    SY_LOG_ERROR("udp_port is 0, no socket to listen");
    return false;
  }

  std::vector<uint16_t> udp_ports;  // ensure order of ports, so can not use std::set
  udp_ports.push_back(source_param_.udp_port);
  if (source_param_.status_port != 0 &&
      std::find(udp_ports.begin(), udp_ports.end(), source_param_.status_port) == udp_ports.end()) {
    udp_ports.push_back(source_param_.status_port);
  }
  if (source_param_.message_port != 0 &&
      std::find(udp_ports.begin(), udp_ports.end(), source_param_.message_port) == udp_ports.end()) {
    udp_ports.push_back(source_param_.message_port);
  }

  for (const auto &port : udp_ports) {
    int fd = createSocket(port, source_param_.multicast_ip, source_param_.host_ip);
    if (fd < 0) {
      return false;
    }
    socket_fds_.push_back(fd);
  }
  recv_threads_.resize(socket_fds_.size());

  init_flag_ = true;
  return true;
}

inline bool SocketSource::start() {
  if (start_flag_) {
    return true;
  }

  if (!init_flag_) {
    SY_LOG_ERROR("socket source not initialized");
    return false;
  }

  to_exit_recv_ = false;
  for (size_t i = 0; i < socket_fds_.size(); ++i) {
    recv_threads_[i] = std::thread(&SocketSource::recvPacket, this, i, false);
  }
  start_flag_ = true;
  return true;
}

inline void SocketSource::stop() {
  if (start_flag_) {
    to_exit_recv_ = true;

    for (size_t i = 0; i < recv_threads_.size(); ++i) {
      if (recv_threads_[i].joinable()) {
        recv_threads_[i].join();
      }
    }

    start_flag_ = false;
  }
}

inline void SocketSource::getItemType(uint32_t& item_type) {
  item_type = item_type_;
  if (start_flag_) {
    SY_LOG_ERROR("Socket source is running, please stop it before getting item type");
    return;
  }
  bool cur_init_flag = init_flag_;
  if (!init()) {
    SY_LOG_ERROR("Socket source init failed");
    return;
  }
  check_type_start_time_ = std::chrono::system_clock::now();
  recvPacket(0, true);  // receive packets to get item type
  init_flag_ = false;   // reset init flag
  for (size_t i = 0; i < socket_fds_.size(); ++i) {
    if (socket_fds_[i] != -1) {
      closesocket(socket_fds_[i]);
      socket_fds_[i] = -1;
    }
  }
  socket_fds_.clear();
  recv_threads_.clear();
  if (cur_init_flag) {
    init();  // it has successfully initialized once, will init fail?
  }

  item_type = item_type_;
}

inline int SocketSource::createSocket(uint16_t port, std::string& multicast_ip, std::string& host_ip) {
  int socket_fd = -1;
  struct sockaddr_in servaddr;
  if ((socket_fd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
    SY_LOG_ERROR("Create socket error for port %u", port);
    return -1;
  }

  char reuse = 1;
  if (setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0) {
    closesocket(socket_fd);
    return -1;
  }

  memset(&servaddr, 0, sizeof(servaddr));
  servaddr.sin_family = AF_INET;
  servaddr.sin_port = htons(port);

  if (!host_ip.empty() && multicast_ip.empty()) {
    servaddr.sin_addr.s_addr = inet_addr(host_ip.c_str());
  } else {
    servaddr.sin_addr.s_addr = INADDR_ANY;
  }

  if (bind(socket_fd, (const sockaddr *)&servaddr, sizeof(servaddr)) < 0) {
    closesocket(socket_fd);
    SY_LOG_ERROR("Bind socket error for port %u", port);
    return -1;
  }

  if (!multicast_ip.empty()) {
    struct ip_mreq mreq;
    mreq.imr_multiaddr.s_addr = inet_addr(multicast_ip.c_str());
    mreq.imr_interface.s_addr = inet_addr(host_ip.c_str());
    setsockopt(socket_fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, reinterpret_cast<const char *>(&mreq), sizeof(mreq));
  }

  int n = 1024 * 1024;
  setsockopt(socket_fd, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char *>(&n), sizeof(n));

  int timeout = 500;  // 0.5 second
  setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO, (const char *)&timeout, sizeof(timeout));

  return socket_fd;
}

inline void SocketSource::recvPacket(uint32_t index, bool check_type) {
  uint32_t timeout_flag = 1;
  uint32_t eagain_count = 1;
  size_t kMaxReadSize = 65536;

  // Set socket to non-blocking mode temporarily to clear kernel buffer
  std::shared_ptr<Buffer> pkt_tmp = cb_get_pkt_(kMaxReadSize);
  u_long mode = 1;
  if (ioctlsocket(socket_fds_[index], FIONBIO, &mode) != 0) {
    SY_LOG_ERROR("ioctlsocket FIONBIO set failed");
  }
  int r = 0;
  while (r >= 0) {
    r = recvfrom(socket_fds_[index], reinterpret_cast<char *>(pkt_tmp->buf()), pkt_tmp->bufSize(), 0, nullptr, nullptr);
  }
  mode = 0;
  if (ioctlsocket(socket_fds_[index], FIONBIO, &mode) != 0) {
    SY_LOG_ERROR("ioctlsocket FIONBIO reset failed");
  }
  pushPacket(pkt_tmp, false);

  while (!to_exit_recv_) {
    std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
    bool is_prefer = false;

    struct sockaddr_in cliaddr;
    socklen_t len = sizeof(cliaddr);
    int n = 0;

    while (-1 == (n = recvfrom(socket_fds_[index], reinterpret_cast<char *>(pkt->buf()), pkt->bufSize(), 0,
                               (struct sockaddr *)&cliaddr, &len)) &&
           errno == EINTR) {
    }
    if (n < 0) {
      int err = WSAGetLastError();
      if (err == WSAETIMEDOUT || err == WSAEWOULDBLOCK) {
        if (eagain_count == timeout_flag) {
          if (index == 0) {
            SY_LOG_INFO("%s", (err == WSAETIMEDOUT ? "WSAETIMEDOUT" : "WSAEWOULDBLOCK"));
            if (check_type) {
              auto now = std::chrono::system_clock::now();
              auto duration = std::chrono::duration_cast<std::chrono::seconds>(now - check_type_start_time_);
              if (duration.count() > 5) {
                SY_LOG_ERROR("Get item type timeout");
                break;
              }
            }
          }
          timeout_flag *= 2;
        }
        eagain_count++;
      } else {
        SY_LOG_ERROR("Recv error %d", err);
      }
    } else {
      if (timeout_flag >= 2) {
        timeout_flag = 1;
        eagain_count = 1;
      }

      if (n >= static_cast<int>(sizeof(InnoCommonHeader))) {
        InnoCommonHeader *header = reinterpret_cast<InnoCommonHeader *>(pkt->buf());

        if (header->version.magic_number != kInnoMagicNumberDataPacket &&
            header->version.magic_number != kInnoMagicNumberStatusPacket) {
          SY_LOG_ERROR("Magic number error: %u", header->version.magic_number);
        } else if (n < static_cast<int>(header->size)) {
          SY_LOG_ERROR("Size mismatch: %d, expected %u", n, header->size);
#ifdef ENABLE_CRC_CHECK
        } else if (!CRC::crc32c_check_header(header)) {
          SY_LOG_ERROR("CRC check failed");
#endif
        } else {
          pkt->setData(header->size);
          is_prefer = true;
        }

        if (check_type && is_prefer) {
          is_prefer = false;
          CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader *>(pkt->buf());
          if (header->version.magic_number == kInnoMagicNumberDataPacket && !isMessageItem(data_pkt_header->type) &&
              !isTableItem(data_pkt_header->type)) {
            item_type_ = data_pkt_header->type;
            pushPacket(pkt, false);
            break;
          }
          auto now = std::chrono::system_clock::now();
          auto duration = std::chrono::duration_cast<std::chrono::seconds>(now - check_type_start_time_);
          if (duration.count() > 5) {
            SY_LOG_ERROR("Get item type timeout");
            break;
          }
        }

      } else {
        SY_LOG_ERROR("Received packet size too small: %d", n);
      }
    }
    pushPacket(pkt, is_prefer);
  }
}
}  // namespace seyond
