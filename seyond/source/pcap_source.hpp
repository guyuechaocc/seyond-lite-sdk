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

#include <pcap.h>

#include <vector>
#include <memory>
#include <chrono>
#include <string>
#include <cstring>

#include <seyond/source/source.hpp>

namespace seyond {

#pragma pack(push, 1)

struct Etherheader {
  uint8_t dest[6];
  uint8_t src[6];
  uint16_t ether_type;
};

struct VlanTag {
  uint16_t vlan_tpid; /* ETH_P_8021Q */
  uint16_t vlan_tci;  /* VLAN TCI */
};

struct iphdr {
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

 private:
  void splitRawFile(bool check_type = false);

  bool is_first_pkt_;
  double elapsed_time_{0.0};
  uint32_t item_type_{INNO_ITEM_TYPE_NONE};

  pcap_t* pcap_;
  std::string pcap_filter_str_;
  bpf_program filter_;
  PcapBuffer cache_[PCAP_CACHE_LENGTH];

  in_addr_t expected_src_ip_{0};
};

inline PcapSource::PcapSource(const SourceParam& param) : Source(param), is_first_pkt_(true) {
  expected_src_ip_ = inet_addr(source_param_.source_ip.c_str());
}

inline PcapSource::~PcapSource() {
  stop();

  if (pcap_ != nullptr) {
    pcap_close(pcap_);
    pcap_ = nullptr;
  }
}

inline bool PcapSource::init() {
  if (init_flag_) {
    return true;
  }

  // compatible with vlan or no vlan
  pcap_filter_str_ = "";
  // pcap_filter_str_ = "udp and src host " + source_param_.source_ip;
  // if (source_param_.use_vlan) {
  //   pcap_filter_str_ = "vlan && " + pcap_filter_str_;
  // }

  char errbuf[PCAP_ERRBUF_SIZE];
  pcap_ = pcap_open_offline(source_param_.pcap_file.c_str(), errbuf);
  if (pcap_ == nullptr) {
    SY_LOG_ERROR("Failed to open pcap file: %s, error: %s",
                 source_param_.pcap_file.c_str(), errbuf);
    return false;
  }

  if (pcap_compile(pcap_, &filter_, pcap_filter_str_.c_str(), 0, PCAP_NETMASK_UNKNOWN) == -1) {
    SY_LOG_ERROR("Failed to compile pcap filter: %s", pcap_filter_str_.c_str());
    return false;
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
  recv_thread_ = std::thread(&PcapSource::splitRawFile, this, false);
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
  splitRawFile(true);
  pcap_close(pcap_);
  pcap_ = nullptr;
  init_flag_ = false;  // reset init flag
  std::memset(cache_, 0, sizeof(cache_));  // clear cache
  if (cur_init_flag) {
    init();  // it has successfully initialized once, will init fail?
  }
  item_type = item_type_;
}

inline void PcapSource::splitRawFile(bool check_type) {
  size_t kMaxReadSize = 65536;
  while (!to_exit_recv_) {
    struct pcap_pkthdr* pcap_header;
    const u_char* pcap_data;
    struct timeval pcap_ts;

    int ret = pcap_next_ex(pcap_, &pcap_header, &pcap_data);

    if (ret < 0) {
      if (check_type) {
        // if cannot find a valid packet, break
        SY_LOG_ERROR("No valid packet found in pcap file: %s", source_param_.pcap_file.c_str());
        break;
      }
      // reach file end
      pcap_close(pcap_);
      pcap_ = nullptr;

      if (source_param_.file_loop) {
        char errbuf[PCAP_ERRBUF_SIZE];
        pcap_ = pcap_open_offline(source_param_.pcap_file.c_str(), errbuf);
        SY_LOG_INFO("Pcap file loop: %s", source_param_.pcap_file.c_str());
        is_first_pkt_ = true;
        std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
        pkt->setStatusCode(ProducerStatus::PRODUCER_STATUS_FILE_REPEAT);
        pushPacket(pkt, false);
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

    std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
    bool is_prefer = false;
    bool is_status_pkt = false;

    if (pcap_offline_filter(&filter_, pcap_header, pcap_data) == 0) {
      continue;
    }
    const iphdr *ip_header = nullptr;

    const struct Etherheader *ether_net = reinterpret_cast<const struct Etherheader *>(pcap_data);
    if (ntohs(ether_net->ether_type) == 0x8100) {
      const VlanTag *vlan = reinterpret_cast<const VlanTag *>(pcap_data + sizeof(Etherheader));
      if (ntohs(vlan->vlan_tci) == 0x0800) {
        ip_header = reinterpret_cast<const iphdr *>(pcap_data + sizeof(Etherheader) + sizeof(VlanTag));
      } else {
        // only parse once vlan tag, could be extended to parse multiple vlan tags (such as QinQ)
        continue;
      }
    } else {
      ip_header = reinterpret_cast<const iphdr*>(pcap_data + sizeof(Etherheader));
    }

    struct in_addr addr;
    addr.s_addr = ip_header->saddr;

    if (ip_header->protocol != IPPROTO_UDP ||
        expected_src_ip_ != addr.s_addr) {
      continue;
    }

    uint16_t total_length = ntohs(ip_header->tot_len);
    uint16_t fragment_offset = ntohs(ip_header->frag_off);
    uint16_t offset = (fragment_offset & 0x1FFF) << 3;
    uint16_t ip_header_length = ip_header->ihl * 4;
    uint16_t id = ntohs(ip_header->id);

    bool more_fragments = fragment_offset & 0x2000;  // IP_MF
    bool dont_fragment = fragment_offset & 0x4000;  // IP_DF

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
      pcap_ts = pcap_header->ts;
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
        pcap_ts = pcap_header->ts;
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

    if (check_type && is_prefer) {
      is_prefer = false;
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (header->version.magic_number == kInnoMagicNumberDataPacket && !isMessageItem(data_pkt_header->type) &&
          !isTableItem(data_pkt_header->type)) {
        item_type_ = data_pkt_header->type;
        pushPacket(pkt, false);
        break;
      }
    }

    // use topic to store pcap file latency
    if (!is_status_pkt && is_prefer) {
      CommonPacketHeader *data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
      if (!isMessageItem(data_pkt_header->type)) {
        double cur_pkt_time = header->ts_start_us;
        double pcap_timestamp = static_cast<double>(pcap_ts.tv_sec) + static_cast<double>(pcap_ts.tv_usec) / 1e6;
        pcap_timestamp *= 1e6;

        double time_diff_us = pcap_timestamp - cur_pkt_time;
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

}  // namespace seyond
