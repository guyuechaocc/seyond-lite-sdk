# Introduction

[中文介绍](README_CN.md) 

**seyond-lite-sdk** is the software development kit (SDK) for the drivers of Seyond Lidars.


# Supported Lidars

The **seyond-lite-sdk** supports the following radars:

- Falcon-K1
- Falcon-K2
- Robin-W
- Robin-E1X
- Robin-E2X
- Robin-E2
- Hummingbird-D1

# Supported Operating Systems

The **seyond-lite-sdk** has been tested and supports the following operating systems:

- Ubuntu (18.04~24.04)
  - gcc (7.5.0+)

- Windows
  - MSVC (VS2019)

- QNX
  - gcc (7.5.0+)

- MacOS
  - Apple Clang (14.0.3+)


# Dependency Libraries

## Code Inclusion
- '[httplib](https://github.com/yhirose/cpp-httplib)' (seyond/thirdparty/httplib.h, for accessing Lidar's HTTP API, License: MIT)
- '[json](https://github.com/nlohmann/json)' (seyond/thirdparty/json.hpp, for JSON parsing, License: MIT)

## Optional Libraries
- 'eigen3' (can be ignored if you do not need built-in coordinate transformations)
- 'PCL' (can be ignored if you do not need visualization tools)
- 'libpcap' (can be ignored if you do not need to parse PCAP files using the libpcap library)


# How to install
## Install
```bash
mkdir -p build
cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j8
sudo make install
```
## Uninstall
```bash
sudo ./uninstall.sh
```
