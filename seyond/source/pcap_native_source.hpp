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

#include <fstream>
#include <vector>
#include <memory>
#include <chrono>
#include <string>
#include <cstring>

#include <seyond/source/source.hpp>

// just include network headers
#ifdef _WIN32
#include <seyond/source/socket_win_source.hpp>
#else
#include <seyond/source/socket_unix_source.hpp>
#endif

#ifndef IP_DF
#define IP_DF 0x4000  // dont fragment flag
#endif
#ifndef IP_MF
#define IP_MF 0x2000  // more fragments flag
#endif
#ifndef IP_OFFMASK
#define IP_OFFMASK 0x1fff  // mask for fragmenting bits
#endif

#ifndef ETHERTYPE_IP
#define ETHERTYPE_IP 0x0800 /* ip protocol */
#endif
#ifndef DLT_LINUX_SLL
#define DLT_LINUX_SLL 113
#endif
#ifndef DLT_EN10MB
#define DLT_EN10MB 1 /* Ethernet (10Mb) */
#endif
#ifndef ETHERTYPE_VLAN
#define ETHERTYPE_VLAN 0x8100 /* IEEE 802.1Q VLAN tagging */
#endif
#ifndef ARPHRD_ETHER
#define ARPHRD_ETHER 1        /* Ethernet 10/100Mbps.  */
#endif

namespace seyond {

#pragma pack(push, 1)
struct PcapHeader {
  uint32_t magic;
  uint16_t version_major;
  uint16_t version_minor;
  int32_t thiszone;
  uint32_t sigfigs;
  uint32_t snaplen;
  uint32_t linktype;
};

struct PcapPktHeader {
  uint64_t ts;
  uint32_t caplen;
  uint32_t len;
};

struct Etherheader {
  uint8_t dest[6];
  uint8_t src[6];
  uint16_t ether_type;
};

struct VlanTag {
  uint16_t vlan_tpid; /* ETH_P_8021Q */
  uint16_t vlan_tci;  /* VLAN TCI */
};

struct SllHeader {
  uint16_t sll_pkttype;  /* packet type */
  uint16_t sll_hatype;   /* link-layer address type */
  uint16_t sll_halen;    /* link-layer address length */
  uint8_t sll_addr[8];   /* link-layer address */
  uint16_t sll_protocol; /* protocol */
};

struct IpHeader {
  uint8_t ihl : 4, version : 4;
  uint8_t tos;
  uint16_t tot_len;
  uint16_t id;
  uint16_t frag_off;
  uint8_t ttl;
  uint8_t protocol;
  uint16_t checksum;
  uint32_t saddr;
  uint32_t dst_addr;
};

struct UdpHeader {
  uint16_t src_port;
  uint16_t dst_port;
  uint16_t length;
  uint16_t checksum;
};

#pragma pack(pop)

struct PcapBuffer {
  uint16_t id = 0;
  uint32_t offset = 0;
  uint32_t len = 0;
  char buf[65536] = {0};
};

static const uint32_t PCAP_CACHE_LENGTH = 64;

class PcapSource : public Source {
 public:
  explicit PcapSource(const SourceParam& param);
  ~PcapSource() override;

  bool init() override;
  bool start() override;
  void getItemType(uint32_t& item_type) override;

  uint64_t getFrameCount() override;
  void seekByIndex(uint64_t index) override;

 private:
  enum CheckType {
    CHECK_TYPE_NONE = 0,
    CHECK_TYPE_ITEM = 1,
    CHECK_FREAM_INDEX = 2,
  };
  void splitRawFile(CheckType check_type);
  int32_t pcapNext(char* buf, size_t size);

  void preProcessRawFile();

  bool is_first_pkt_;
  double elapsed_time_{0.0};
  uint32_t item_type_{INNO_ITEM_TYPE_NONE};

  std::ifstream pcap_file_;
  char pcap_pkt_data_[65536]{0};
  PcapBuffer cache_[64];
  PcapHeader pcap_file_header_;

  uint32_t expected_src_ip_{0};

  std::mutex file_mutex_;
  uint64_t last_frame_index_{0};
  bool is_frame_index_ready_{false};
  std::streampos last_pkt_pos_{0};
  std::vector<std::streampos> frame_index_;
};

inline PcapSource::PcapSource(const SourceParam& param) : Source(param), is_first_pkt_(true) {
  expected_src_ip_ = inet_addr(source_param_.source_ip.c_str());
}

inline PcapSource::~PcapSource() {
  stop();
}

inline bool PcapSource::init() {
  if (init_flag_) {
    return true;
  }

  pcap_file_.open(source_param_.pcap_file, std::ios::binary);
  if (!pcap_file_.is_open()) {
    SY_LOG_ERROR("Failed to open pcap file: %s", source_param_.pcap_file.c_str());
    return false;
  }
  pcap_file_.read(reinterpret_cast<char*>(&pcap_file_header_), sizeof(PcapHeader));
  if (pcap_file_.gcount() != sizeof(PcapHeader)) {
    SY_LOG_ERROR("Failed to read pcap file header: %s", source_param_.pcap_file.c_str());
    return false;
  }

  if (pcap_file_header_.linktype != DLT_EN10MB && pcap_file_header_.linktype != DLT_LINUX_SLL) {
    SY_LOG_ERROR("Unsupported pcap link type: %u", pcap_file_header_.linktype);
    return false;
  }

  if (source_param_.enable_progress_drag) {
    preProcessRawFile();
  }

  init_flag_ = true;
  return true;
}

inline bool PcapSource::start() {
  if (start_flag_) {
    return true;
  }

  if (!init_flag_) {
    SY_LOG_ERROR("Pcap source not initialized");
    return false;
  }

  to_exit_recv_ = false;
  is_first_pkt_ = true;
  recv_thread_ = std::thread(&PcapSource::splitRawFile, this, CHECK_TYPE_NONE);
  start_flag_ = true;
  return true;
}

inline void PcapSource::getItemType(uint32_t& item_type) {
  item_type = item_type_;
  if (start_flag_) {
    SY_LOG_ERROR("Pcap source is running, please stop it before getting item type");
    return;
  }
  bool cur_init_flag = init_flag_;
  if (!init()) {
    SY_LOG_ERROR("Failed to initialize pcap source");
    return;
  }
  splitRawFile(CHECK_TYPE_ITEM);
  pcap_file_.clear();
  pcap_file_.close();
  init_flag_ = false;  // reset init flag
  std::memset(cache_, 0, sizeof(cache_));  // clear cache
  if (cur_init_flag) {
    init();  // it has successfully initialized once, will init fail?
  }
  item_type = item_type_;
}

inline void PcapSource::splitRawFile(CheckType check_type) {
  size_t kMaxReadSize = 65536;
  while (!to_exit_recv_) {
    struct PcapPktHeader pcap_header;
    double pcap_time_us = 0.0;
    int ret = pcapNext(reinterpret_cast<char *>(&pcap_header), sizeof(pcap_header));
    if (pcap_header.caplen > sizeof(pcap_pkt_data_)) {
      SY_LOG_ERROR("Packet caplen %u exceeds buffer size %zu, skip this packet", pcap_header.caplen,
                   sizeof(pcap_pkt_data_));
      // skip this packet
      pcap_file_.seekg(pcap_header.caplen, std::ios::cur);
      continue;
    }
    if (ret == 0) {
      ret = pcapNext(pcap_pkt_data_, pcap_header.caplen);
    }

    if (ret < 0) {
      if (check_type == CHECK_TYPE_ITEM) {
        // if cannot find a valid packet, break
        SY_LOG_ERROR("No valid packet found in pcap file: %s", source_param_.pcap_file.c_str());
        break;
      } else if (check_type == CHECK_FREAM_INDEX) {
        break;
      }

      if (ret == -2) {
        if (source_param_.file_loop) {
          pcap_file_.clear();
          pcap_file_.seekg(sizeof(PcapHeader), std::ios::beg);  // skip pcap file header
          is_first_pkt_ = true;
          std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
          pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_FILE_REPEAT);
          pushPacket(pkt, false);
          SY_LOG_INFO("Pcap file loop: %s", source_param_.pcap_file.c_str());
          continue;
        } else {
          SY_LOG_INFO("Reached end of pcap file: %s", source_param_.pcap_file.c_str());
          to_exit_recv_ = true;
          std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
          pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_EXIT);
          pushPacket(pkt, false);
          break;
        }
      }

      if (ret == -3 || ret == -1) {
        SY_LOG_ERROR("Failed to read pcap file: %s", source_param_.pcap_file.c_str());
        to_exit_recv_ = true;
        std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
        pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_EXIT);
        pushPacket(pkt, false);
        break;
      }
    }

    std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
    bool is_prefer = false;
    bool is_status_pkt = false;

    const char *packet = pcap_pkt_data_;
    const struct IpHeader *ip_header = nullptr;

    if (pcap_file_header_.linktype == DLT_EN10MB) {
      const struct Etherheader *ether_net = reinterpret_cast<const struct Etherheader *>(packet);
      // https://support.huawei.com/enterprise/zh/doc/EDOC1100088136
      if (ntohs(ether_net->ether_type) == ETHERTYPE_VLAN) {
        const VlanTag *vlan = reinterpret_cast<const VlanTag *>(packet + sizeof(Etherheader));
        if (ntohs(vlan->vlan_tci) == ETHERTYPE_IP) {
          ip_header = reinterpret_cast<const IpHeader *>(packet + sizeof(Etherheader) + sizeof(VlanTag));
        } else {
          // only parse once vlan tag, could be extended to parse multiple vlan tags (such as QinQ)
          continue;
        }
      } else if (ntohs(ether_net->ether_type) == ETHERTYPE_IP) {
        ip_header = reinterpret_cast<const IpHeader *>(packet + sizeof(Etherheader));
      } else {
        continue;
      }
    } else if (pcap_file_header_.linktype == DLT_LINUX_SLL) {
      // https://www.tcpdump.org/linktypes/LINKTYPE_LINUX_SLL.html
      const SllHeader *linux_sll = reinterpret_cast<const SllHeader *>(packet);
      // only handle arphrd_type and protocol (Ethernet + IP)
      if (ntohs(linux_sll->sll_hatype) == ARPHRD_ETHER && ntohs(linux_sll->sll_protocol) == ETHERTYPE_IP) {
        ip_header = reinterpret_cast<const IpHeader *>(packet + sizeof(SllHeader));
      } else {
        continue;
      }
    }

    if (ip_header == nullptr) {
      continue;
    }

    struct in_addr addr;
    addr.s_addr = ip_header->saddr;
    if (ip_header->version != 4 || ip_header->protocol != IPPROTO_UDP || expected_src_ip_ != addr.s_addr) {
      continue;
    }

    uint16_t total_length = ntohs(ip_header->tot_len);
    uint16_t fragment_offset = ntohs(ip_header->frag_off);
    uint16_t offset = (fragment_offset & IP_OFFMASK) << 3;
    uint16_t ip_header_length = ip_header->ihl * 4;
    uint16_t id = ntohs(ip_header->id);

    bool more_fragments = fragment_offset & IP_MF;
    bool dont_fragment = fragment_offset & IP_DF;

    if (offset == 0) {
      // Port filter out here
      // const UdpHeader* udp_header =
      //     reinterpret_cast<const UdpHeader*>(reinterpret_cast<const char *>(ip_header) + ip_header_length);
      // uint16_t dest_port = ntohs(udp_header->dst_port);
      // if (dest_port != source_param_.udp_port) {
      //   // dst port filter out here
      //   pushPacket(pkt, false);
      //   continue;
      // }
    }


    if ((!more_fragments && offset == 0) || dont_fragment) {
      uint16_t header_len = ip_header_length + sizeof(UdpHeader);
      uint16_t payload_len = total_length - header_len;
      std::memcpy(pkt->buf(), reinterpret_cast<const char *>(ip_header) + header_len, payload_len);
      InnoCommonHeader *header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
      pkt->setData(header->size);
      pcap_time_us = static_cast<double>(pcap_header.ts & 0xFFFFFFFF) * 1e6 + static_cast<double>(pcap_header.ts >> 32);
    } else {
      PcapBuffer *pkt_buf = &cache_[id & (PCAP_CACHE_LENGTH - 1)];

      if (pkt_buf->id != id) {
        pkt_buf->id = id;
        pkt_buf->offset = 0;
        pkt_buf->len = 0;
      }

      if (offset != pkt_buf->offset) {
        if (offset != 0) {
          SY_LOG_WARN("offset %u != expected %u", offset, pkt_buf->offset);
          pushPacket(pkt, false);
          continue;
        }
        SY_LOG_WARN("offset %u != expected %u, reset buffer", offset, pkt_buf->offset);
        pkt_buf->offset = 0;
        pkt_buf->len = 0;
      }

      uint16_t header_len = ip_header_length;
      // first fragment
      if (offset == 0) {
        header_len += sizeof(UdpHeader);
      }
      uint16_t payload_len = total_length - header_len;

      if (pkt_buf->len + payload_len > sizeof(pkt_buf->buf)) {
        SY_LOG_WARN("Buffer overflow, len: %u", pkt_buf->len + payload_len);
        pkt_buf->offset = 0;
        pkt_buf->len = 0;
        pushPacket(pkt, false);
        continue;
      }

      std::memcpy(pkt_buf->buf + pkt_buf->len, reinterpret_cast<const char *>(ip_header) + header_len, payload_len);
      pkt_buf->len += payload_len;
      pkt_buf->offset += total_length - ip_header_length;

      if (!more_fragments) {
        std::memcpy(pkt->buf(), pkt_buf->buf, pkt_buf->len);
        pkt->setData(pkt_buf->len);
        pcap_time_us =
            static_cast<double>(pcap_header.ts & 0xFFFFFFFF) * 1e6 + static_cast<double>(pcap_header.ts >> 32);
      } else {
        pushPacket(pkt, false);
        continue;
      }
    }

    InnoCommonHeader* header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
    is_status_pkt = false;
    if (header->version.magic_number != kInnoMagicNumberDataPacket &&
        header->version.magic_number != kInnoMagicNumberStatusPacket) {
      SY_LOG_INFO("Magic number error: 0x%x", header->version.magic_number);
    } else if (header->size > pkt->dataSize()) {
      SY_LOG_ERROR("Size mismatch: %zu, expected %u", pkt->dataSize(), header->size);
#ifdef ENABLE_CRC_CHECK
    } else if (!CRC::crc32c_check_header(header)) {
      SY_LOG_ERROR("CRC check failed");
#endif
    } else {
      is_prefer = true;
    }
    if (header->version.magic_number == kInnoMagicNumberStatusPacket) {
      is_status_pkt = true;
    }

    if ((check_type == CHECK_TYPE_ITEM) && is_prefer) {
      is_prefer = false;
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (header->version.magic_number == kInnoMagicNumberDataPacket && !isMessageItem(data_pkt_header->type) &&
          !isTableItem(data_pkt_header->type)) {
        item_type_ = data_pkt_header->type;
        pushPacket(pkt, false);
        break;
      }
    }

    if (check_type == CHECK_FREAM_INDEX && is_prefer && !is_status_pkt) {
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (isMessageItem(data_pkt_header->type) || isTableItem(data_pkt_header->type)) {
        pushPacket(pkt, false);
        continue;
      }
      if (is_first_pkt_) {
        is_first_pkt_ = false;
      } else {
        if (data_pkt_header->idx != last_frame_index_) {
          frame_index_.push_back(last_pkt_pos_);
        }
      }
      last_pkt_pos_ = pcap_file_.tellg();
      last_frame_index_ = data_pkt_header->idx;
      pushPacket(pkt, false);
      continue;
    }

    // use topic to store pcap file latency
    if (!is_status_pkt && is_prefer) {
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (!isMessageItem(data_pkt_header->type)) {
        double cur_pkt_time = header->ts_start_us;
        double time_diff_us = pcap_time_us - cur_pkt_time;
        data_pkt_header->topic = static_cast<uint16_t>(time_diff_us);
        CRC::update_crc32c_header(header);  // update crc
      }
    }

    bool is_data_pkt = false;
    if (is_prefer && !is_status_pkt) {
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (!isMessageItem(data_pkt_header->type) && !isTableItem(data_pkt_header->type)) {
        is_data_pkt = true;
      }
    }

    if (is_data_pkt && source_param_.speed_control) {
      if (is_first_pkt_) {
        auto start_time = std::chrono::system_clock::now();
        double pkt_start_time = header->ts_start_us / 1e6;

        elapsed_time_ = std::chrono::duration<double>(start_time.time_since_epoch()).count() - pkt_start_time;
        is_first_pkt_ = false;
      } else {
        auto now = std::chrono::system_clock::now();
        double cur_pkt_time = header->ts_start_us / 1e6;

        double need_sleep_time =
            elapsed_time_ + cur_pkt_time - std::chrono::duration<double>(now.time_since_epoch()).count();
        if (need_sleep_time > 0) {
          std::this_thread::sleep_for(std::chrono::duration<double>(need_sleep_time));
        }
      }
    }

    pushPacket(pkt, is_prefer);
  }
}

inline int32_t PcapSource::pcapNext(char* buf, size_t size) {
  if (!pcap_file_.is_open()) {
    SY_LOG_ERROR("Pcap file is not open");
    return -1;
  }

  {
    std::lock_guard<std::mutex> lock(file_mutex_);
    pcap_file_.read(reinterpret_cast<char*>(buf), size);
  }

  if (pcap_file_.eof()) {
    return -2;
  }

  if (pcap_file_.fail()) {
    return -3;
  }

  return 0;
}

inline void PcapSource::preProcessRawFile() {
  if (is_frame_index_ready_) {
    return;
  }
  std::streampos init_pos = pcap_file_.tellg();  // record the position of the first packet
  frame_index_.clear();
  frame_index_.push_back(pcap_file_.tellg());  // first pcap packet position
  splitRawFile(CHECK_FREAM_INDEX);
  pcap_file_.clear();
  pcap_file_.seekg(init_pos, std::ios::beg);
  is_first_pkt_ = true;
  is_frame_index_ready_ = true;
}

inline uint64_t PcapSource::getFrameCount() {
  return frame_index_.size();
}

inline void PcapSource::seekByIndex(uint64_t index) {
  if (index >= frame_index_.size()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(file_mutex_);
    pcap_file_.clear();
    pcap_file_.seekg(frame_index_[index], std::ios::beg);
    std::memset(cache_, 0, sizeof(cache_));
  }
  // speed control reset
  is_first_pkt_ = true;
}

}  // namespace seyond
