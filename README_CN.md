# 介绍

[English Version](README.md) 

**seyond-lite-sdk** 是Seyond雷达的驱动软件开发工具包（SDK）。

# 支持的雷达

**seyond-lite-sdk** 支持的雷达如下。

- Falcon-K1
- Falcon-K2
- Robin-W
- Robin-E1X
- Robin-E2X
- Robin-E2
- Hummingbird-D1

# 支持的操作系统

**seyond-lite-sdk** 已测试支持的操作系统如下。

- Ubuntu (18.04~24.04)
  - gcc (7.5.0+)

- Windows
  - MSVC (VS2019)

- QNX
  - gcc (7.5.0+)

- MacOS
  - Apple Clang (14.0.3+)


# 依赖的第三方库

## 源码包含
- '[httplib](https://github.com/yhirose/cpp-httplib)' (seyond/thirdparty/httplib.h, 用于Lidar的 HTTP API 访问，License: MIT)
- '[json](https://github.com/nlohmann/json)' (seyond/thirdparty/json.hpp, 用于JSON解析，License: MIT)

## 可选
- 'eigen3' (如不需要内置坐标变换，可忽略)
- 'PCL' (如不需要可视化工具，可忽略)
- 'libpcap' (如不需要使用使用libpcap库解析PCAP文件，可忽略)


# 如何安装
## 安装
```bash
mkdir -p build
cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j8
sudo make install
```
## 卸载
```bash
sudo ./uninstall.sh
```
