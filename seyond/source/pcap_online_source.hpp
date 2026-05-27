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
#include <seyond/source/pcap_source.hpp>

namespace seyond {

class PcapOnlineSource : public Source {
 public:
  explicit PcapOnlineSource(const SourceParam& param);
  ~PcapOnlineSource() override;

  bool init() override;
  bool start() override;
  void getItemType(uint32_t& item_type) override;

 private:
  bool initDevice(std::string dev_name);
  bool findDevice();
  void pcapLoop(bool check_type = false);
  static void packetHandler(u_char* user, const struct pcap_pkthdr* pkthdr, const u_char* packet);
  void parsePacket(const struct pcap_pkthdr* pcap_header, const u_char* pcap_data);

  bool check_type_;
  double elapsed_time_;
  uint32_t item_type_{INNO_ITEM_TYPE_NONE};

  pcap_t* pcap_;
  pcap_if_t* alldevs_;
  pcap_if_t* current_dev_;
  bool device_found_;
  std::string device_name_;
  std::string pcap_filter_str_;
  bpf_program filter_;
  PcapBuffer cache_[PCAP_CACHE_LENGTH];
};

inline PcapOnlineSource::PcapOnlineSource(const SourceParam& param) : Source(param) {
  device_found_ = false;
}

inline PcapOnlineSource::~PcapOnlineSource() {
  stop();

  if (pcap_ != nullptr) {
    pcap_close(pcap_);
    pcap_ = nullptr;
  }
}

inline bool PcapOnlineSource::init() {
  if (init_flag_) {
    return true;
  }

  // use dst port can only filter out no fragments data
  pcap_filter_str_ = "udp and src host " + source_param_.source_ip;
  if (source_param_.use_vlan) {
    pcap_filter_str_ = "vlan && " + pcap_filter_str_;
  }

  if (!findDevice()) {
    return false;
  }

  if (!initDevice(device_name_)) {
    return false;
  }


  init_flag_ = true;
  return true;
}

inline bool PcapOnlineSource::start() {
  if (start_flag_) {
    return true;
  }

  if (!init_flag_) {
    SY_LOG_ERROR("Pcap source not initialized");
    return false;
  }

  to_exit_recv_ = false;
  recv_thread_ = std::thread(&PcapOnlineSource::pcapLoop, this, false);
  start_flag_ = true;
  return true;
}

inline void PcapOnlineSource::getItemType(uint32_t& item_type) {
  item_type = item_type_;
  if (start_flag_) {
    SY_LOG_ERROR("Pcap online source is running, please stop it before getting item type");
    return;
  }
  bool cur_init_flag = init_flag_;
  if (!init()) {
    SY_LOG_ERROR("Failed to initialize pcap source");
    return;
  }
  check_type_ = true;  // set check type to true
  pcapLoop(true);
  if (pcap_ != nullptr) {
    pcap_close(pcap_);
    pcap_ = nullptr;
  }
  pcap_freecode(&filter_);
  pcap_ = nullptr;
  init_flag_ = false;  // reset init flag
  std::memset(cache_, 0, sizeof(cache_));  // clear cache
  if (cur_init_flag) {
    init();  // it has successfully initialized once, will init fail?
  }
  item_type = item_type_;
}

inline bool PcapOnlineSource::initDevice(std::string dev_name) {
  char errbuf[PCAP_ERRBUF_SIZE];
  pcap_ = pcap_open_live(dev_name.c_str(), BUFSIZ, 0, 1000, errbuf);
  if (pcap_ == nullptr) {
    SY_LOG_ERROR("Failed to open interface %s: %s",
                 dev_name.c_str(), errbuf);
    return false;
  }

  if (pcap_compile(pcap_, &filter_, pcap_filter_str_.c_str(), 0, PCAP_NETMASK_UNKNOWN) == -1) {
    SY_LOG_ERROR("Failed to compile pcap filter: %s", pcap_filter_str_.c_str());
    return false;
  }

  if (pcap_setfilter(pcap_, &filter_) == -1) {
    SY_LOG_ERROR("Failed to set pcap filter: %s", pcap_filter_str_.c_str());
    return false;
  }
  return true;
}

inline bool PcapOnlineSource::findDevice() {
  if (device_found_) {
    SY_LOG_INFO("Device already found: %s", device_name_.c_str());
    return true;
  }
  char errbuf[PCAP_ERRBUF_SIZE];
  if (pcap_findalldevs(&alldevs_, nullptr) == -1) {
    SY_LOG_ERROR("Failed to find pcap devices: %s", errbuf);
    return false;
  }

  for (pcap_if_t* dev = alldevs_; dev != nullptr; dev = dev->next) {
    std::string dev_name(dev->name);

    // Check if the device is suitable
    if (dev->flags & PCAP_IF_UP && !(dev->flags & PCAP_IF_LOOPBACK)) {
      current_dev_ = dev;
      SY_LOG_INFO("Trying to open device: %s", dev->name);
      device_name_ = dev->name;
      if (!initDevice(device_name_)) {
        continue;
      }
      std::thread check_thread([this]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (!device_found_) {
          pcap_breakloop(pcap_);
          SY_LOG_INFO("break pcap loop, %s cannot receive data", device_name_.c_str());
        }
      });
      pcap_setnonblock(pcap_, 1, errbuf);  // Set non-blocking mode, otherwise pcap_breakloop may not work as expected
      pcap_loop(pcap_, 0, packetHandler, reinterpret_cast<u_char*>(this));

      if (check_thread.joinable()) {
        check_thread.join();
      }
      // close tested device before testing next device
      if (pcap_ != nullptr) {
        pcap_close(pcap_);
        pcap_ = nullptr;
      }
      if (device_found_) {
        SY_LOG_INFO("Suitable network device found: %s", device_name_.c_str());
        break;
      }
    }
  }
  // ensure pcap is closed after testing all devices
  if (pcap_ != nullptr) {
    pcap_close(pcap_);
    pcap_ = nullptr;
  }
  pcap_freecode(&filter_);
  pcap_freealldevs(alldevs_);
  if (!device_found_) {
    SY_LOG_ERROR("No suitable network device found");
    return false;
  }
  return true;
}

inline void PcapOnlineSource::packetHandler(u_char* user, const struct pcap_pkthdr* pcap_header,
                                            const u_char* pcap_data) {
  if (user == nullptr) {
    return;
  }

  PcapOnlineSource* source = reinterpret_cast<PcapOnlineSource*>(user);
  source->parsePacket(pcap_header, pcap_data);
}

inline void PcapOnlineSource::parsePacket(const struct pcap_pkthdr* pcap_header, const u_char* pcap_data) {
  if (pcap_header == nullptr || pcap_data == nullptr) {
    SY_LOG_ERROR("Invalid packet header or data");
    return;
  }
  size_t kMaxReadSize = 65536;
  std::shared_ptr<Buffer> pkt = cb_get_pkt_(kMaxReadSize);
  bool is_prefer = false;

  const iphdr *ip_header = nullptr;
  const struct Etherheader *ether_net = reinterpret_cast<const struct Etherheader *>(pcap_data);

  if (ntohs(ether_net->ether_type) == 0x8100) {
    const VlanTag* vlan = reinterpret_cast<const VlanTag*>(pcap_data + sizeof(Etherheader));
    if (ntohs(vlan->vlan_tci) == 0x0800) {
      ip_header = reinterpret_cast<const iphdr*>(pcap_data + sizeof(Etherheader) + sizeof(VlanTag));
    } else {
      // only parse once vlan tag, could be extended to parse multiple vlan tags (such as QinQ)
      return;
    }
  } else {
    ip_header = reinterpret_cast<const iphdr*>(pcap_data + sizeof(Etherheader));
  }

  uint16_t total_length = ntohs(ip_header->tot_len);
  uint16_t fragment_offset = ntohs(ip_header->frag_off);
  uint16_t offset = (fragment_offset & 0x1FFF) << 3;
  uint16_t ip_header_length = ip_header->ihl * 4;
  uint16_t id = ntohs(ip_header->id);

  bool more_fragments = fragment_offset & 0x2000;  // IP_MF
  bool dont_fragment = fragment_offset & 0x4000;   // IP_DF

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
    InnoCommonHeader* header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
    pkt->setData(header->size);
  } else {
    PcapBuffer* pkt_buf = &cache_[id & (PCAP_CACHE_LENGTH - 1)];

    if (pkt_buf->id != id) {
      pkt_buf->id = id;
      pkt_buf->offset = 0;
      pkt_buf->len = 0;
    }

    if (offset != pkt_buf->offset) {
      if (offset != 0) {
        SY_LOG_WARN("offset %u != expected %u", offset, pkt_buf->offset);
        pushPacket(pkt, false);
        return;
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
      return;
    }

    std::memcpy(pkt_buf->buf + pkt_buf->len, reinterpret_cast<const char *>(ip_header) + header_len, payload_len);
    pkt_buf->len += payload_len;
    pkt_buf->offset += total_length - ip_header_length;

    if (!more_fragments) {
      std::memcpy(pkt->buf(), pkt_buf->buf, pkt_buf->len);
      pkt->setData(pkt_buf->len);
    } else {
      pushPacket(pkt, false);
      return;
    }
  }

  InnoCommonHeader* header = reinterpret_cast<InnoCommonHeader*>(pkt->buf());
  if (header->version.magic_number != kInnoMagicNumberDataPacket &&
      header->version.magic_number != kInnoMagicNumberStatusPacket) {
  } else if (header->size > pkt->dataSize()) {
    SY_LOG_ERROR("Size mismatch: %zu, expected %u", pkt->dataSize(), header->size);
#ifdef ENABLE_CRC_CHECK
  } else if (!CRC::crc32c_check_header(header)) {
    SY_LOG_ERROR("CRC check failed");
#endif
  } else {
    is_prefer = true;
  }

  if (!device_found_ && is_prefer) {
    device_found_ = true;
    pcap_breakloop(pcap_);
    return;
  }

  if (check_type_ && is_prefer) {
    is_prefer = false;
    CommonPacketHeader* data_pkt_header = reinterpret_cast<CommonPacketHeader*>(pkt->buf());
    if (header->version.magic_number == kInnoMagicNumberDataPacket && !isMessageItem(data_pkt_header->type) &&
        !isTableItem(data_pkt_header->type)) {
      item_type_ = data_pkt_header->type;
      pushPacket(pkt, false);
      pcap_breakloop(pcap_);  // stop the loop after getting item type
      return;
    }
  }

  pushPacket(pkt, is_prefer);
}

inline void PcapOnlineSource::pcapLoop(bool check_type) {
  check_type_ = check_type;
  pcap_loop(pcap_, -1, packetHandler, reinterpret_cast<u_char*>(this));
}

}  // namespace seyond
